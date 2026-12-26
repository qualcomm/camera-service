/*
* Copyright (c) 2016, 2020-2021, The Linux Foundation. All rights reserved.
*
* Redistribution and use in source and binary forms, with or without
* modification, are permitted provided that the following conditions are
* met:
*     * Redistributions of source code must retain the above copyright
*       notice, this list of conditions and the following disclaimer.
*     * Redistributions in binary form must reproduce the above
*       copyright notice, this list of conditions and the following
*       disclaimer in the documentation and/or other materials provided
*       with the distribution.
*     * Neither the name of The Linux Foundation nor the names of its
*       contributors may be used to endorse or promote products derived
*       from this software without specific prior written permission.
*
* THIS SOFTWARE IS PROVIDED "AS IS" AND ANY EXPRESS OR IMPLIED
* WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT
* ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS
* BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
* CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
* SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
* BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
* WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE
* OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN
* IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*
* Changes from Qualcomm Technologies, Inc. are provided under the following license:
* Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
* SPDX-License-Identifier: BSD-3-Clause-Clear
*/

#define LOG_TAG "RecorderClient"

#include <type_traits>
#include <chrono>
#include <thread>
#include <map>
#include <fcntl.h>
#include <dirent.h>
#include <dlfcn.h>
#include <sys/mman.h>
#include <sys/ioctl.h>
#ifdef HAVE_BINDER
#include <binder/Parcel.h>
#include <binder/ProcessState.h>
#include <binder/IPCThreadState.h>
#else
#include <cstring>
#include <functional>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>
#include <unordered_set>
#endif // HAVE_BINDER

#if TARGET_ION_ABI_VERSION >= 2
#include <linux/dma-buf.h>
#endif

#ifndef HAVE_BINDER
#include "common/config/qmmf_config.h"
#endif
#include "qmmf-sdk/qmmf_vendor_tag_descriptor.h"
#include "recorder/src/client/qmmf_recorder_client.h"
#include "recorder/src/service/qmmf_recorder_common.h"

#ifdef LOG_LEVEL_KPI
volatile uint32_t kpi_debug_level = BASE_KPI_FLAG;
int ftrace_fd = -1;
#endif

uint32_t qmmf_log_level;

namespace qmmf {

namespace recorder {

//
// This file has implementation of following classes:
//
// - RecorderClient    : Delegation to binder proxy <IRecorderService>
//                       and implementation of binder CB.
// - BpRecorderService : Binder proxy implementation.
// - BpRecorderServiceCallback : Binder CB proxy implementation.
// - BnRecorderServiceCallback : Binder CB stub implementation.
//

#ifdef HAVE_BINDER
using namespace android;
using ::std::underlying_type;
#else
class RecorderServiceProxy: public IRecorderService {
 public:

  RecorderServiceProxy() {
  }

  ~RecorderServiceProxy() {
    QMMF_DEBUG("%s: Enter", __func__);

    if (socket_ != -1) {
      close(socket_);
    }
    service_cb_handler_.reset();
    QMMF_DEBUG("%s: Exit", __func__);
  }

  status_t Connect (const std::shared_ptr<IRecorderServiceCallback>& service_cb,
                    uint32_t* client_id) {
    // Connect to Server socket
    socket_ = socket(AF_UNIX, SOCK_STREAM, 0);
    if (socket_ == -1) {
      QMMF_ERROR("%s: sock failure %s", __func__, strerror(errno));
      return -errno;
    }

    // Set up server address
    std::string path{"/run/cam_server/le_cam_socket"};
    sockaddr_un addr;
    addr.sun_family = AF_UNIX;
    auto size = path.size();
    snprintf(addr.sun_path, size+1, "%s", path.c_str());
    addr.sun_path[size+1] = '\0';
    if (connect(socket_, (struct sockaddr *)&addr, sizeof(addr)) == -1) {
      close(socket_);
      QMMF_ERROR("%s: connect failure %s", __func__, strerror(errno));
      return -errno;
    }

    RecorderClientReqMsg cmd;
    status_t ret;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_GET_SUPPORTED_INTERFACE_VER);
    ret = SendRequest(cmd);
    if (ret != 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret != 0)
      return ret;

    ret = resp.status();
    if (ret != 0)
      return ret;

    // Add here MD5 sums of more supported qmmf.proto contents
    const std::unordered_set<std::string_view> kSupportedInterfaceVersions = {
      QMMF_CURRENT_INTERFACE_VER
    };

    bool found = false;
    for (auto i = 0; i < resp.get_supported_interface_ver_resp().vers_size(); ++i) {
      const std::string& ver = resp.get_supported_interface_ver_resp().vers(i);
      if (kSupportedInterfaceVersions.find(ver) != kSupportedInterfaceVersions.end()) {
        found = true;
        break;
      }
    }

    if (!found) {
      QMMF_ERROR ("%s: Not compatible server interface", __func__);
      QMMF_INFO ("%s: Supported server interface versions:", __func__);
      for (auto i = 0; i < resp.get_supported_interface_ver_resp().vers_size(); ++i) {
        const std::string& ver = resp.get_supported_interface_ver_resp().vers(i);
        QMMF_INFO ("%s: \t %s", __func__, ver.c_str());
      }
      QMMF_INFO ("%s: Supported client interface versions:", __func__);
      for (const auto& ver : kSupportedInterfaceVersions) {
        QMMF_INFO ("%s: \t %.*s", __func__, static_cast<int>(ver.size()), ver.data());
      }
      return -1;
    }

    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_CONNECT);
    ret = SendRequest(cmd);
    if (ret != 0)
      return ret;

    ret = RecvResponse(resp);
    if (ret != 0)
      return ret;

    ret = resp.status();
    if (ret != 0)
      return ret;

    *client_id = resp.connect_resp().client_id();

    // Callback handler
    ret = service_cb->Init(*client_id);
    if(ret != 0)
      return ret;
    // CallbackSocketReady
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_CALLBACK_SOCKET_READY);
    cmd.mutable_callback_socket_ready()->set_client_id(*client_id);
    ret = SendRequest(cmd);
    if (ret != 0)
      return ret;

    ret = RecvResponse(resp);
    if (ret != 0)
      return ret;

    service_cb_handler_ = service_cb;
    ret = resp.status();
    return ret;
  }

  status_t Disconnect(const uint32_t client_id) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_DISCONNECT);
    cmd.mutable_disconnect()->set_client_id(client_id);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret != 0)
      return ret;

    ret = resp.status();
    return ret;
  }

  status_t StartCamera(const uint32_t client_id, const uint32_t camera_id,
                       const float framerate,
                       const CameraExtraParam& extra_param,
                       bool enable_result_cb) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_START_CAMERA);
    cmd.mutable_start_camera()->set_client_id(client_id);
    cmd.mutable_start_camera()->set_camera_id(camera_id);
    cmd.mutable_start_camera()->set_framerate(framerate);
    cmd.mutable_start_camera()->set_enable_result_cb(enable_result_cb);
    const void *extra_data = extra_param.GetAndLock();
    size_t extra_param_size = extra_param.Size();
    std::string *data = new std::string(
        reinterpret_cast<const char*>(extra_data), extra_param_size);
    cmd.mutable_start_camera()->set_allocated_extra_params(data);
    extra_param.ReturnAndUnlock(extra_data);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    ret = resp.status();
    return ret;
  }

  status_t StopCamera(const uint32_t client_id, const uint32_t camera_id) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_STOP_CAMERA);
    cmd.mutable_stop_camera()->set_client_id(client_id);
    cmd.mutable_stop_camera()->set_camera_id(camera_id);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    ret = resp.status();
    return ret;
  }

  status_t CreateVideoTrack(const uint32_t client_id,
                            const uint32_t track_id,
                            const VideoTrackParam& params,
                            const VideoExtraParam& xtraparam) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_CREATE_VIDEOTRACK);
    cmd.mutable_create_video_track()->set_client_id(client_id);
    cmd.mutable_create_video_track()->set_track_id(track_id);

    VideoTrackParamMsg *vparam = cmd.mutable_create_video_track()->mutable_video_params();
    vparam->set_camera_id(params.camera_id);
    vparam->set_width(params.width);
    vparam->set_height(params.height);
    vparam->set_framerate(params.framerate);
    vparam->set_format(static_cast<VideoFormatMsg>(params.format));
    vparam->set_rotation(static_cast<RotationMsg>(params.rotation));
    vparam->set_xtrabufs(params.xtrabufs);
    vparam->set_flags(static_cast<VideoFlagsMsg>(params.flags));
    vparam->set_colorimetry(static_cast<uint32_t>(params.colorimetry));

    const void *extra_data = xtraparam.GetAndLock();
    size_t extra_param_size = xtraparam.Size();
    std::string *data = new std::string(
        reinterpret_cast<const char*>(extra_data), extra_param_size);
    cmd.mutable_create_video_track()->set_allocated_extra_params(data);
    xtraparam.ReturnAndUnlock(extra_data);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    ret = resp.status();
    return ret;
  }

  status_t DeleteVideoTrack(const uint32_t client_id,
                           const uint32_t track_id) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_DELETE_VIDEOTRACK);
    cmd.mutable_delete_video_track()->set_client_id(client_id);
    cmd.mutable_delete_video_track()->set_track_id(track_id);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    ret = resp.status();
    return ret;
  }

  status_t StartVideoTracks(const uint32_t client_id,
                            const std::unordered_set<uint32_t>& track_ids) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_START_VIDEOTRACKS);
    cmd.mutable_start_video_tracks()->set_client_id(client_id);

    for (auto it = track_ids.begin(); it != track_ids.end(); it++) {
      cmd.mutable_start_video_tracks()->add_id(*it);
    }

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;


    ret = resp.status();
    return ret;
  }

  status_t StopVideoTracks(const uint32_t client_id,
                           const std::unordered_set<uint32_t>& track_ids) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_STOP_VIDEOTRACKS);
    cmd.mutable_stop_video_tracks()->set_client_id(client_id);

    for (auto it = track_ids.begin(); it != track_ids.end(); it++) {
      cmd.mutable_stop_video_tracks()->add_id(*it);
    }

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    ret = resp.status();
    return ret;
  }

  status_t ReturnTrackBuffer(const uint32_t client_id,
                             const uint32_t track_id,
                             std::vector<BnBuffer> &buffers) {

    QMMF_DEBUG("%s Enter", __func__);
    QMMF_VERBOSE("%s INPARAM: track_id[%u]", __func__, track_id);
    for (const BnBuffer& buffer : buffers) {
      QMMF_VERBOSE("%s INPARAM: buffers[%s]", __func__,
          buffer.ToString().c_str());
    }
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_RETURN_TRACKBUFFER);
    cmd.mutable_return_track_buffer()->set_client_id(client_id);
    cmd.mutable_return_track_buffer()->set_track_id(track_id);

    uint32_t size = buffers.size();
    for (uint32_t i = 0; i < size; i++) {
      BufferInfoMsg* buffer = cmd.mutable_return_track_buffer()->add_buffers();
      buffer->set_ion_fd(buffers[i].ion_fd);
      buffer->set_ion_meta_fd(buffers[i].ion_meta_fd);
      buffer->set_img_id(buffers[i].img_id);
      buffer->set_size(buffers[i].size);
      buffer->set_timestamp(buffers[i].timestamp);
      buffer->set_seqnum(buffers[i].seqnum);
      buffer->set_buffer_id(buffers[i].buffer_id);
      buffer->set_flags(buffers[i].flags);
      buffer->set_capacity(buffers[i].capacity);
    }

    status_t ret;
    RecorderClientRespMsg resp;
    {
      std::lock_guard<std::mutex> lock(socket_lock_);
      ret = SendRequest(cmd);
      if (ret < 0)
        return ret;
    }
    return ret;
  }

  status_t SetVideoTrackParam(const uint32_t client_id,
                              const uint32_t track_id,
                              VideoParam type,
                              void *param, size_t size) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_SET_VIDEOTRACK_PARAMS);
    cmd.mutable_set_video_track_param()->set_client_id(client_id);
    cmd.mutable_set_video_track_param()->set_track_id(track_id);
    cmd.mutable_set_video_track_param()->set_type(static_cast<VIDEO_PARAM>(type));

    std::string *data = new std::string(
        reinterpret_cast<const char*>(param), size);
    cmd.mutable_set_video_track_param()->set_allocated_param(data);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    ret = resp.status();
    return ret;
  }

  status_t CaptureImage(const uint32_t client_id, const uint32_t camera_id,
                        const ImageGroupType &pad_group,
                        const SnapshotType type, const uint32_t n_burst,
                        const std::vector<CameraMetadata> &meta) {
    QMMF_DEBUG("%s Enter Proxy (Dynamic)", __func__);
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_DYNAMIC_CAPTURE_IMAGE);
    cmd.mutable_dynamic_capture_image()->set_client_id(client_id);
    cmd.mutable_dynamic_capture_image()->set_camera_id(camera_id);
    cmd.mutable_dynamic_capture_image()->set_type(static_cast<SNAPSHOT_TYPE>(type));
    cmd.mutable_dynamic_capture_image()->set_n_burst(n_burst);

    // Serialize pad_groups (ImageGroupType)
    for (const auto &group : pad_group) {
      ImageGroup *group_msg = cmd.mutable_dynamic_capture_image()->add_pad_groups();
      for (const auto &pad : group) {
        group_msg->add_pads(pad);
      }
    }

    // Serialize metadata array
    uint32_t size = meta.size();
    for (uint32_t i = 0; i < size; i++) {
      const camera_metadata_t *meta_buffer = meta[i].getAndLock();
      uint32_t size = CameraMetadata::get_camera_metadata_compact_size(meta_buffer);
      std::string *data = cmd.mutable_dynamic_capture_image()->add_meta();
      data->resize(size);
      CameraMetadata::copy_camera_metadata(&data->at(0), data->size(), meta_buffer);
      const_cast<CameraMetadata&>(meta[i]).unlock(meta_buffer);
    }

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    ret = resp.status();
    QMMF_DEBUG("%s Exit Proxy (Dynamic)", __func__);
    return ret;
  }

  status_t CaptureImage(const uint32_t client_id, const uint32_t camera_id,
                        const SnapshotType type, const uint32_t n_images,
                        const std::vector<CameraMetadata> &meta) {
    QMMF_DEBUG("%s Enter Proxy", __func__);
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_CAPTURE_IMAGE);
    cmd.mutable_capture_image()->set_client_id(client_id);
    cmd.mutable_capture_image()->set_camera_id(camera_id);
    cmd.mutable_capture_image()->set_type(static_cast<SNAPSHOT_TYPE>(type));
    cmd.mutable_capture_image()->set_n_images(n_images);

    uint32_t size = meta.size();
    for (uint32_t i = 0; i < size; i++) {
      const camera_metadata_t *meta_buffer = meta[i].getAndLock();
      uint32_t size = CameraMetadata::get_camera_metadata_compact_size(meta_buffer);
      std::string *data = cmd.mutable_capture_image()->add_meta();
      data->resize(size);
      CameraMetadata::copy_camera_metadata(&data->at(0), data->size(), meta_buffer);
      const_cast<CameraMetadata&>(meta[i]).unlock(meta_buffer);
    }

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    ret = resp.status();
    QMMF_DEBUG("%s Exit Proxy", __func__);
    return ret;
  }

  status_t ConfigImageCapture(const uint32_t client_id,
                              const uint32_t camera_id,
                              const uint32_t image_id,
                              const ImageParam &param,
                              const ImageExtraParam &xtraparam) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_CONFIG_IMAGECAPTURE);
    cmd.mutable_config_image_capture()->set_client_id(client_id);
    cmd.mutable_config_image_capture()->set_camera_id(camera_id);
    cmd.mutable_config_image_capture()->set_image_id(image_id);

    ImageParamMsg *iparam = cmd.mutable_config_image_capture()->mutable_image_param();
    iparam->set_mode(static_cast<ImageModeMsg>(param.mode));
    iparam->set_width(param.width);
    iparam->set_height(param.height);
    iparam->set_format(static_cast<ImageFormatMsg>(param.format));
    iparam->set_quality(param.quality);
    iparam->set_rotation(static_cast<RotationMsg>(param.rotation));

    const void *extra_data = xtraparam.GetAndLock();
    size_t extra_param_size = xtraparam.Size();
    std::string *data = new std::string(
        reinterpret_cast<const char*>(extra_data), extra_param_size);
    cmd.mutable_config_image_capture()->set_allocated_extra_param(data);
    xtraparam.ReturnAndUnlock(extra_data);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    ret = resp.status();
    return ret;
  }

  status_t CancelCaptureImage(const uint32_t client_id,
                              const uint32_t camera_id,
                              const uint32_t image_id,
                              const bool cache) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_CANCEL_IMAGECAPTURE);
    cmd.mutable_cancel_image_capture()->set_client_id(client_id);
    cmd.mutable_cancel_image_capture()->set_camera_id(camera_id);
    cmd.mutable_cancel_image_capture()->set_image_id(image_id);
    cmd.mutable_cancel_image_capture()->set_cache(cache);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    ret = resp.status();
    return ret;
  }

  status_t ReturnImageCaptureBuffer(const uint32_t client_id,
                                    const uint32_t camera_id,
                                    const int32_t buffer_id) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_RETURN_IMAGECAPTURE_BUFFER);
    cmd.mutable_return_image_capture_buffer()->set_client_id(client_id);
    cmd.mutable_return_image_capture_buffer()->set_camera_id(camera_id);
    cmd.mutable_return_image_capture_buffer()->set_buffer_id(buffer_id);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    ret = resp.status();
    return ret;
  }

  status_t SetCameraParam(const uint32_t client_id,
                          const uint32_t camera_id,
                          const CameraMetadata &meta) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_SET_CAMERA_PARAMS);
    cmd.mutable_set_camera_param()->set_client_id(client_id);
    cmd.mutable_set_camera_param()->set_camera_id(camera_id);

    const camera_metadata_t *meta_buffer = meta.getAndLock();
    uint32_t size = CameraMetadata::get_camera_metadata_compact_size(meta_buffer);
    std::string *data = new std::string;
    data->resize(size);
    auto copy_ptr = CameraMetadata::copy_camera_metadata(&data->at(0), data->size(), meta_buffer);
    if (!copy_ptr) {
      QMMF_ERROR ("%s: Failed to copy metadata", __func__);
      return -1;
    }

    cmd.mutable_set_camera_param()->set_allocated_meta(data);
    const_cast<CameraMetadata&>(meta).unlock(meta_buffer);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    ret = resp.status();
    return ret;
  }

  status_t GetCameraParam(const uint32_t client_id,
                          const uint32_t camera_id,
                          CameraMetadata &meta) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_GET_CAMERA_PARAMS);
    cmd.mutable_get_camera_param()->set_client_id(client_id);
    cmd.mutable_get_camera_param()->set_camera_id(camera_id);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return false;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    const std::string& data = resp.get_camera_param_resp().meta();
    uint8_t *raw_buf = new uint8_t[data.size()];
    camera_metadata_t *meta_buffer =
        CameraMetadata::copy_camera_metadata(raw_buf, data.size(),
            reinterpret_cast<const camera_metadata_t *>(data.data()));
    if (!meta_buffer) {
      QMMF_ERROR ("%s: Failed to copy metadata", __func__);
      return -1;
    }
    meta.clear();
    meta.acquire(meta_buffer);

    ret = resp.status();
    return ret;
  }

  status_t SetCameraSessionParam(const uint32_t client_id,
                          const uint32_t camera_id,
                          const CameraMetadata &meta) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_SET_CAMERA_SESSION_PARAMS);
    cmd.mutable_set_camera_session_param()->set_client_id(client_id);
    cmd.mutable_set_camera_session_param()->set_camera_id(camera_id);

    const camera_metadata_t *meta_buffer = meta.getAndLock();
    uint32_t size = CameraMetadata::get_camera_metadata_compact_size(meta_buffer);

    std::string *data = new std::string;
    data->resize(size);
    auto copy_ptr = CameraMetadata::copy_camera_metadata(&data->at(0), data->size(), meta_buffer);
    if (!copy_ptr) {
      QMMF_ERROR ("%s: Failed to copy metadata", __func__);
      return -1;
    }
    cmd.mutable_set_camera_session_param()->set_allocated_meta(data);
    const_cast<CameraMetadata&>(meta).unlock(meta_buffer);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    ret = resp.status();
    return ret;
  }

  status_t SetVHDR(const uint32_t client_id,
                   const uint32_t camera_id,
                   const int32_t mode) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_SET_VHDR);
    cmd.mutable_set_vhdr()->set_client_id(client_id);
    cmd.mutable_set_vhdr()->set_camera_id(camera_id);
    cmd.mutable_set_vhdr()->set_mode(mode);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    ret = resp.status();
    return ret;
  }

  status_t SetSHDR(const uint32_t client_id,
                   const uint32_t camera_id,
                   const bool enable) {
    // Dead code — SHDR not supported on this target (non-binder/QLI build)
    return 0;
  }

  status_t GetDefaultCaptureParam(const uint32_t client_id,
                                  const uint32_t camera_id,
                                  CameraMetadata &meta) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_GET_DEFAULT_CAPTURE_PARAMS);
    cmd.mutable_get_default_capture_param()->set_client_id(client_id);
    cmd.mutable_get_default_capture_param()->set_camera_id(camera_id);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return false;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    const std::string& data = resp.get_default_capture_param_resp().meta();
    uint8_t *raw_buf = new uint8_t[data.size()];
    camera_metadata_t *meta_buffer =
        CameraMetadata::copy_camera_metadata(raw_buf, data.size(),
            reinterpret_cast<const camera_metadata_t *>(data.data()));
    if (!meta_buffer) {
      QMMF_ERROR ("%s: Failed to copy metadata", __func__);
      return -1;
    }

    meta.clear();
    meta.acquire(meta_buffer);

    ret = resp.status();
    return ret;
  }

  status_t GetCamStaticInfo(const uint32_t client_id,
                            std::vector<CameraMetadata> &meta) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_GET_CAMERA_STATIC_INFO);
    cmd.mutable_get_cam_static_info()->set_client_id(client_id);
    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0) {
      return ret;
    }

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0) {
      return ret;
    }

    for (const auto &meta_proto: resp.get_cam_static_info_resp().caps()) {
      CameraMetadata caps;
      uint8_t *raw_buf = new uint8_t[meta_proto.size()];
      camera_metadata_t *meta_buffer =
          CameraMetadata::copy_camera_metadata (raw_buf, meta_proto.size(),
              reinterpret_cast<const camera_metadata_t *>(meta_proto.data()));
      if (!meta_buffer) {
        QMMF_ERROR ("%s: Failed to copy metadata", __func__);
        return -1;
      }
      caps.clear();
      caps.acquire(meta_buffer);
      meta.push_back(caps);
    }
    return resp.status();
  }

  status_t GetFeatureCapabilities(const uint32_t client_id,
                                  FeatureCapabilityMap& capabilities) {
    // BUILD REQUEST
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_GET_FEATURE_CAPABILITIES);
    cmd.mutable_get_feature_caps()->set_client_id(client_id);

    status_t ret = SendRequest(cmd);
    if (ret < 0) return ret;

    // RECEIVE RESPONSE
    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0) return ret;

    // DESERIALIZE proto → FeatureCapabilityMap
    for (const auto& entry : resp.get_feature_caps_resp().entries()) {
      CameraFeatureKey key = static_cast<CameraFeatureKey>(entry.key());
      CameraFeatureCapability cap;
      cap.type = static_cast<FeatureValueType>(entry.type());
      switch (cap.type) {
        case TYPE_BOOL:  cap.bool_value  = entry.bool_value();  break;
        case TYPE_INT32: cap.int_value   = entry.int_value();   break;
        case TYPE_FLOAT: cap.float_value = entry.float_value(); break;
        default: break;
      }
      capabilities[key] = cap;
    }
    QMMF_DEBUG("%s: Deserialized %zu feature capability entries",
               __func__, capabilities.size());
    return static_cast<status_t>(resp.status());
  }

  status_t GetCameraCharacteristics(const uint32_t client_id,
                                    const uint32_t camera_id,
                                    CameraMetadata &meta) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_GET_CAMERA_CHARACTERISTICS);
    cmd.mutable_get_camera_characteristics()->set_client_id(client_id);
    cmd.mutable_get_camera_characteristics()->set_camera_id(camera_id);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    const std::string& data = resp.get_camera_characteristics_resp().meta();
    uint8_t *raw_buf = new uint8_t[data.size()];
    camera_metadata_t *meta_buffer =
        CameraMetadata::copy_camera_metadata(raw_buf, data.size(),
            reinterpret_cast<const camera_metadata_t *>(data.data()));
    if (!meta_buffer) {
      QMMF_ERROR ("%s: Failed to copy metadata", __func__);
      return -1;
    }

    meta.clear();
    meta.acquire(meta_buffer);

    return resp.status();
  }

  status_t GetVendorTagDescriptor(std::shared_ptr<VendorTagDescriptor> &desc) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_GET_VENDOR_TAG_DESCRIPTOR);

    status_t ret;
    ret = SendRequest(cmd);
    if (ret < 0)
      return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0)
      return ret;

    const std::string& data = resp.get_vendor_tag_descriptor_resp().descs();
    desc->readFromBuffer(reinterpret_cast<const uint8_t *>(data.data()));

    return resp.status();
  }

  status_t GetOfflineParams(const uint32_t client_id,
                            const OfflineCameraInputParams &in_params,
                            OfflineCameraOutputParams &out_params) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_GET_OFFLINE_CAMERA_PARAMS);

    auto *req = cmd.mutable_get_offline_camera_params();
    req->set_client_id(client_id);

    auto *in = req->mutable_in_params();

    for (auto id : in_params.camera_id) {
      in->add_camera_id(id);
    }

    in->set_width(in_params.width);
    in->set_height(in_params.height);

    status_t ret = SendRequest(cmd);
    if (ret < 0) return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0) return ret;

    ret = resp.status();
    if (ret != 0) return ret;

    const auto &out_msg = resp.get_offline_camera_params_resp().out_params();
    out_params.size = out_msg.size();

    return 0;
  }

  status_t CreateOfflineProcess(const uint32_t client_id,
                                const OfflineCameraCreateParams &params) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_CREATE_OFFLINE_CAMERA);

    auto *req = cmd.mutable_create_offline_camera();
    req->set_client_id(client_id);

    auto *p = req->mutable_params();

    for (auto id : params.camera_id) {
      p->add_camera_id(id);
    }

    auto *in_buf = p->mutable_in_buffer();
    in_buf->set_width(params.in_buffer.width);
    in_buf->set_height(params.in_buffer.height);
    in_buf->set_format(static_cast<VideoFormatMsg>(params.in_buffer.format));

    auto *out_buf = p->mutable_out_buffer();
    out_buf->set_width(params.out_buffer.width);
    out_buf->set_height(params.out_buffer.height);
    out_buf->set_format(static_cast<VideoFormatMsg>(params.out_buffer.format));

    p->set_process_mode(
        static_cast<OfflinePostProcModeMsg>(params.process_mode));

    status_t ret = SendRequest(cmd);
    if (ret < 0) return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0) return ret;

    return resp.status();
  }

  status_t ProcOfflineProcess(const uint32_t client_id, const BnBuffer &in_buf0,
                              const BnBuffer &in_buf1, const BnBuffer &out_buf,
                              const CameraMetadata &meta) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_PROCESS_OFFLINE_CAMERA);

    auto *req = cmd.mutable_process_offline_camera();
    req->set_client_id(client_id);

    auto *p = req->mutable_process_params();
    p->add_in_buf_fd(in_buf0.buffer_id);
    p->add_in_buf_fd(in_buf1.buffer_id);
    p->set_out_buf_fd(out_buf.buffer_id);

    const camera_metadata_t *meta_buffer = meta.getAndLock();
    if (!meta_buffer) {
      QMMF_ERROR("%s: meta.getAndLock() returned null", __func__);
      return -EINVAL;
    }

    const uint32_t compact_size =
        CameraMetadata::get_camera_metadata_compact_size(meta_buffer);
    if (compact_size == 0) {
      p->mutable_meta()->clear();
    } else {
      std::string *bytes = p->mutable_meta();
      bytes->resize(compact_size);
      void *copied = CameraMetadata::copy_camera_metadata(
          &(*bytes)[0], compact_size, meta_buffer);
      if (!copied) {
        const_cast<CameraMetadata &>(meta).unlock(meta_buffer);
        QMMF_ERROR("%s: Failed to copy frame metadata (size=%u)", __func__,
                   compact_size);
        return -EINVAL;
      }
    }
    const_cast<CameraMetadata &>(meta).unlock(meta_buffer);

    std::vector<int> fds;
    fds.push_back(in_buf0.buffer_id);
    fds.push_back(out_buf.buffer_id);

    status_t ret = SendRequest(cmd, fds);
    if (ret < 0) return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0) return ret;

    return static_cast<status_t>(resp.status());
  }

  status_t DestroyOfflineProcess(const uint32_t client_id) {
    RecorderClientReqMsg cmd;
    cmd.set_command(RECORDER_SERVICE_CMDS::RECORDER_DESTROY_OFFLINE_CAMERA);

    auto *req = cmd.mutable_destroy_offline_camera();
    req->set_client_id(client_id);

    status_t ret = SendRequest(cmd);
    if (ret < 0) return ret;

    RecorderClientRespMsg resp;
    ret = RecvResponse(resp);
    if (ret < 0) return ret;

    return resp.status();
  }

 private:
  status_t SendRequest(RecorderClientReqMsg &cmd,
                       const std::vector<int> &fds = {}) {
    uint8_t offset = 4;
    auto msg_size = cmd.ByteSizeLong();
    auto buf_size = msg_size + offset;
    void *buffer = malloc(buf_size);
    struct cmsghdr *cmsg = NULL;
    struct msghdr msg = {0};
    struct iovec io;

    if (!buffer) {
      QMMF_DEBUG("%s: Memory Allocation failed!", __func__);
      return -ENOMEM;
    }

    *(static_cast<uint32_t *>(buffer)) = msg_size;
    cmd.SerializeToArray(static_cast<uint8_t *>(buffer) + offset, msg_size);

    io.iov_base = buffer;
    io.iov_len = buf_size;
    msg.msg_iov = &io;
    msg.msg_iovlen = 1;

    char cmsgbuf[CMSG_SPACE(fds.size() * sizeof(int32_t))] = {0};
    if (!fds.empty()) {
      msg.msg_control = cmsgbuf;
      msg.msg_controllen = sizeof(cmsgbuf);
      cmsg = CMSG_FIRSTHDR(&msg);
      cmsg->cmsg_level = SOL_SOCKET;
      cmsg->cmsg_type = SCM_RIGHTS;
      cmsg->cmsg_len = CMSG_LEN(fds.size() * sizeof(int32_t));
      memmove(CMSG_DATA(cmsg), fds.data(), fds.size() * sizeof(int32_t));
    }

    ssize_t bytes_sent = sendmsg(socket_, (struct msghdr *)&msg, MSG_NOSIGNAL);
    free(buffer);
    if (bytes_sent == -1) {
      return -errno;
    }

    QMMF_DEBUG("%s: Sent to server cmd: %u, buf_size:%ld, bytes:%ld", __func__,
               cmd.command(), buf_size, bytes_sent);
    return 0;
  }

  status_t RecvResponse(RecorderClientRespMsg &resp) {
    char buffer[kMaxSocketBufSize] = {0};
    uint32_t msg_sz = 0;
    ssize_t bytes_read = recv(socket_, &msg_sz, sizeof(msg_sz), 0);
    if (bytes_read < 0) {
      QMMF_ERROR("%s: recv failure %s", __func__, strerror(errno));
      return -1;
    }

    if (bytes_read == 0) {
      QMMF_ERROR("Connection closed");
      return -1;
    }

    if (bytes_read != sizeof(msg_sz)) {
      QMMF_ERROR("Error in reading message size");
      return -1;
    }

    if (msg_sz > kMaxSocketBufSize) {
      QMMF_ERROR("Message size too large: %u", msg_sz);
      return -1;
    }

    ssize_t bytes_handled = recv(socket_, buffer, msg_sz, MSG_WAITALL);
    if (bytes_handled != msg_sz) {
      return -1;
    }

    if (!resp.ParseFromArray(buffer, msg_sz)) {
      QMMF_ERROR(" %s Failed to parse message",__func__);
      return -1;
    }

    QMMF_DEBUG("%s: Received from server: %u bytes:%ld",
      __func__, resp.command(), bytes_handled);

    return 0;
  }

  std::shared_ptr<IRecorderServiceCallback> service_cb_handler_;
  int socket_;
  std::mutex socket_lock_;
};
#endif // HAVE_BINDER

RecorderClient::RecorderClient()
    : recorder_service_(nullptr),
      death_notifier_(nullptr),
      ion_device_(-1),
      client_id_(0),
      metadata_cb_(nullptr),
      vendor_tag_desc_(nullptr) {

  QMMF_GET_LOG_LEVEL();
  QMMF_KPI_GET_MASK();
#ifndef HAVE_BINDER
  assert (qmmf_property_get != NULL);
#endif

  QMMF_KPI_DETAIL();
  QMMF_INFO("%s Enter ", __func__);

#ifdef ANDROID_O_OR_ABOVE
  ProcessState::initWithDriver("/dev/vndbinder");
#endif

#ifdef USE_LIBGBM
  gbm_fd_ = open("/dev/dma_heap/qcom,system", O_RDONLY | O_CLOEXEC);

  if (gbm_fd_ < 0) {
    QMMF_WARN ("%s: Failed to open /dev/dma_heap/qcom,system, "
      "Falling back to /dev/dma_heap/system", __func__);
    gbm_fd_ = open ("/dev/dma_heap/system", O_RDONLY | O_CLOEXEC);
  }

  if (gbm_fd_ < 0) {
    QMMF_WARN("%s: Falling back to /dev/ion \n", __func__);
    gbm_fd_ = open("/dev/ion", O_RDONLY | O_CLOEXEC);
  }
  assert(gbm_fd_ >= 0);

#ifdef HAVE_ANDROID_UTILS
  std::string libname = "libgbm.so";
#else
  std::string libname = "libgbm.so. " + std::string(GBM_VER);
#endif

  libgbm_handle_ = dlopen(libname.c_str(), RTLD_LAZY);
  char* err = dlerror();

  assert(libgbm_handle_ != NULL);

  gbm_perform_ =reinterpret_cast<gbm_perform_fnp*>(
      dlsym(libgbm_handle_,"gbm_perform"));
  gbm_bo_destroy_ =reinterpret_cast<gbm_bo_destroy_fnp*>(
      dlsym(libgbm_handle_,"gbm_bo_destroy"));
  gbm_bo_import_ =reinterpret_cast<gbm_bo_import_fnp*>(
      dlsym(libgbm_handle_,"gbm_bo_import"));
  gbm_device_destroy_ =reinterpret_cast<gbm_device_destroy_fnp*>(
      dlsym(libgbm_handle_,"gbm_device_destroy"));
  gbm_create_device_ =reinterpret_cast<gbm_create_device_fnp*>(
      dlsym(libgbm_handle_,"gbm_create_device"));
  char* dlsym_err = dlerror();
  if (dlsym_err != NULL) {
    assert(gbm_perform_);
    assert(gbm_bo_destroy_);
    assert(gbm_bo_import_);
    assert(gbm_device_destroy_);
    assert(gbm_create_device_);
  }

  gbm_device_ = gbm_create_device_(gbm_fd_);

  if (NULL == gbm_device_) {
    dlclose(libgbm_handle_);
  }

  assert(NULL != gbm_device_);
#endif // USE_LIBGBM

#ifdef HAVE_BINDER
  sp<ProcessState> proc(ProcessState::self());
  proc->startThreadPool();
#endif // HAVE_BINDER
  QMMF_INFO("%s Exit (0x%p)", __func__, this);
}

RecorderClient::~RecorderClient() {

  QMMF_INFO("%s Enter ", __func__);
  QMMF_KPI_DETAIL();

#ifdef HAVE_BINDER
  recorder_service_.clear();
  recorder_service_ = nullptr;
#else
  recorder_service_.reset();
#endif // HAVE_BINDER

#ifdef USE_LIBGBM
  gbm_device_destroy_(gbm_device_);
  if (NULL != libgbm_handle_) {
    dlclose(libgbm_handle_);
  }
  close(gbm_fd_);
#endif // USE_LIBGBM

  QMMF_INFO("%s Exit 0x%p", __func__, this);
}

status_t RecorderClient::Connect(const RecorderCb& cb) {

  QMMF_DEBUG("%s Enter ", __func__);
  QMMF_KPI_DETAIL();
  std::lock_guard<std::mutex> lock(lock_);

  if (CheckServiceStatus()) {
    QMMF_WARN("%s Client is already connected to service!", __func__);
    return 0;
  }

  ion_device_ = open("/dev/dma_heap/qcom,system", O_RDONLY | O_CLOEXEC);

  if (ion_device_ < 0) {
    QMMF_WARN ("%s: Failed to open /dev/dma_heap/qcom,system, "
      "Falling back to /dev/dma_heap/system", __func__);
    ion_device_ = open ("/dev/dma_heap/system", O_RDONLY | O_CLOEXEC);
  }

  if (ion_device_ < 0) {
    QMMF_WARN("%s: Falling back to /dev/ion \n", __func__);
    ion_device_ = open("/dev/ion", O_RDONLY | O_CLOEXEC);
  }
  if (ion_device_ < 0) {
    QMMF_ERROR("%s: Can't open Ion device!", __func__);
    return -ENODEV;
  }

  recorder_cb_ = cb;

  NotifyServerDeathCB death_cb = [&] { ServiceDeathHandler(); };

#ifdef HAVE_BINDER
  death_notifier_ = new DeathNotifier(death_cb);
#else
  death_notifier_ = std::make_unique<DeathNotifier>(death_cb);
#endif // HAVE_BINDER

  if (nullptr == death_notifier_.get()) {
    QMMF_ERROR("%s Unable to allocate death notifier!", __func__);
    return -ENOMEM;
  }

  uint32_t client_id;
#ifdef HAVE_BINDER
  sp<IBinder> service_handle;
  sp<IServiceManager> service_manager = defaultServiceManager();

  // getService() retries once per second, which can leave the client idle for
  // up to a second after the service is published. Poll every 10 ms instead,
  // keeping a five-second timeout.
  const String16 service_name(QMMF_RECORDER_SERVICE_NAME);
  const auto discovery_start = std::chrono::steady_clock::now();
  const auto discovery_deadline = discovery_start + std::chrono::seconds(5);
  bool waiting_logged = false;
  for (;;) {
    service_handle = service_manager->checkService(service_name);
    if (service_handle != nullptr) {
      break;
    }
    if (!waiting_logged) {
      QMMF_INFO("%s: Waiting for %s; retry every 10 ms for up to 5 seconds",
          __func__, QMMF_RECORDER_SERVICE_NAME);
      waiting_logged = true;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= discovery_deadline) {
      break;
    }
    const auto next_retry = now + std::chrono::milliseconds(10);
    std::this_thread::sleep_until(next_retry < discovery_deadline ?
        next_retry : discovery_deadline);
  }
  const auto discovery_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - discovery_start).count();
  QMMF_INFO("%s: Recorder service discovery %s after %lld ms",
      __func__, service_handle != nullptr ? "ready" : "timed out",
      static_cast<long long>(discovery_ms));
  if (service_handle.get() == nullptr) {
    QMMF_ERROR("%s Can't get (%s) service", __func__,
        QMMF_RECORDER_SERVICE_NAME);
    return -ENODEV;
  }

  recorder_service_ = interface_cast<IRecorderService>(service_handle);
  IInterface::asBinder(recorder_service_)->linkToDeath(death_notifier_);

  sp<ServiceCallbackHandler> handler = new ServiceCallbackHandler(this);
  auto ret = recorder_service_->Connect(handler, &client_id);
  if (0 != ret) {
    QMMF_ERROR("%s Can't connect to (%s) service", __func__,
        QMMF_RECORDER_SERVICE_NAME);
  }
#else

  recorder_service_ = std::make_unique<RecorderServiceProxy>();

  std::shared_ptr<ServiceCallbackHandler> handler =
      std::make_shared<ServiceCallbackHandler>(this);
  auto ret = recorder_service_->Connect(handler, &client_id);
  if (0 != ret) {
    QMMF_ERROR("%s Can't connect to (%s) service", __func__,
        QMMF_RECORDER_SERVICE_NAME);
    return ret;
  }

#endif // HAVE_BINDER
  client_id_ = client_id;
  QMMF_INFO("%s: client_id(%d)", __func__, client_id);

  track_cb_list_.clear();

#ifndef CAMERA_HAL1_SUPPORT
#ifdef ENABLE_OFFLINE_JPEG
  if (vendor_tag_desc_ == nullptr) {
    vendor_tag_desc_ = std::make_shared<VendorTagDescriptor>();
    ret = GetVendorTagDescriptor(vendor_tag_desc_);
    if (0 != ret) {
      QMMF_ERROR("%s: Unable to GetVendorTagDescriptor : %d\n", __func__, ret);
      return ret;
    }

    // Set the global descriptor to use with camera metadata
    ret =
        VendorTagDescriptor::setAsGlobalVendorTagDescriptor(vendor_tag_desc_);
    if (0 != ret) {
      QMMF_ERROR("%s: Unable to setAsGlobalVendorTagDescriptor : %d", __func__,
                 ret);
      return ret;
    }
  }
#endif
#endif

  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::Disconnect() {

  QMMF_DEBUG("%s Enter ", __func__);
  QMMF_KPI_DETAIL();
  std::lock_guard<std::mutex> lock(lock_);

  if (!CheckServiceStatus()) {
    return -ENODEV;
  }

  auto ret = recorder_service_->Disconnect(client_id_);
  if (0 != ret) {
    QMMF_ERROR("%s Disconnect failed!", __func__);
  }

#ifdef HAVE_BINDER
  recorder_service_->asBinder(recorder_service_)->
      unlinkToDeath(death_notifier_);

  recorder_service_.clear();
  recorder_service_ = nullptr;

  death_notifier_.clear();
  death_notifier_ = nullptr;
#else
  {
    std::unique_lock<std::mutex> lock(disconnect_lock_);
    wait_for_disconnect_.Signal();
  }

  recorder_service_.reset();
  death_notifier_.reset();
#endif // HAVE_BINDER

  track_cb_list_.clear();

  if (ion_device_ > 0) {
    close(ion_device_);
    ion_device_ = -1;
  }
  client_id_ = 0;

  vendor_tag_desc_.reset();

  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::StartCamera(const uint32_t camera_id,
                                     const float framerate,
                                     const CameraExtraParam& extra_param,
                                     const CameraResultCb &result_cb) {
  bool enable_result_cb = false;
  QMMF_DEBUG("%s Enter ", __func__);
  QMMF_KPI_DETAIL();
  std::lock_guard<std::mutex> lock(lock_);

  if (!CheckServiceStatus()) {
    return -ENODEV;
  }

  if (nullptr != result_cb) {
    metadata_cb_ = result_cb;
    enable_result_cb = true;
  }

  assert(client_id_ > 0);
  auto ret = recorder_service_->StartCamera(client_id_, camera_id, framerate,
                                            extra_param,
                                            enable_result_cb);
  if (0 != ret) {
    QMMF_ERROR("%s StartCamera failed!", __func__);
    return ret;
  }

#ifndef CAMERA_HAL1_SUPPORT
  if (vendor_tag_desc_ == nullptr) {
    vendor_tag_desc_ = std::make_shared<VendorTagDescriptor>();
    ret = GetVendorTagDescriptor(vendor_tag_desc_);
    if (0 != ret) {
      QMMF_ERROR("%s: Unable to GetVendorTagDescriptor : %d\n", __func__, ret);
      return ret;
    }

    // Set the global descriptor to use with camera metadata
    ret =
        VendorTagDescriptor::setAsGlobalVendorTagDescriptor(vendor_tag_desc_);
    if (0 != ret) {
      QMMF_ERROR("%s: Unable to setAsGlobalVendorTagDescriptor : %d", __func__,
                 ret);
      return ret;
    }
  }
#endif

  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::StopCamera(const uint32_t camera_id) {

  QMMF_DEBUG("%s Enter ", __func__);
  QMMF_KPI_DETAIL();

  std::lock_guard<std::mutex> lock(lock_);

  if (!CheckServiceStatus()) {
    return -ENODEV;
  }

  assert(client_id_ > 0);
  auto ret = recorder_service_->StopCamera(client_id_, camera_id);
  if (0 != ret) {
    QMMF_ERROR("%s StopCamera failed!", __func__);
  }
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::CreateVideoTrack(const uint32_t track_id,
                                          const VideoTrackParam& param,
                                          const VideoExtraParam& xtraparam,
                                          const TrackCb& cb) {

  QMMF_DEBUG("%s Enter ", __func__);
  QMMF_KPI_DETAIL();

  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(track_id != 0);

  if (track_cb_list_.count(track_id) != 0) {
    QMMF_ERROR("%s track_id(%d) already exists!", __func__, track_id);
    return -EINVAL;
  }

  assert(client_id_ > 0);
  auto ret = recorder_service_->CreateVideoTrack(client_id_, track_id,
                                                 param, xtraparam);
  if (0 != ret) {
    QMMF_ERROR("%s CreateVideoTrackWithExtraParam failed!", __func__);
  } else {
    std::lock_guard<std::mutex> l(track_cb_lock_);
    track_cb_list_.emplace(track_id, cb);
  }

  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::DeleteVideoTrack(const uint32_t track_id) {

  QMMF_DEBUG("%s Enter track_id(%d)", __func__, track_id);
  QMMF_KPI_DETAIL();

  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }

  if (track_cb_list_.count(track_id) == 0) {
    QMMF_ERROR("%s Invalid track_id(%d)!", __func__, track_id);
    return -EINVAL;
  }

  assert(client_id_ > 0);
  auto ret = recorder_service_->DeleteVideoTrack(client_id_, track_id);
  if (0 != ret) {
    QMMF_ERROR("%s track_id(%d) DeleteVideoTrack failed!", __func__, track_id);
  } else {
    std::lock_guard<std::mutex> l(track_cb_lock_);
    track_cb_list_.erase(track_id);
  }

  {
    std::lock_guard<std::mutex> l(track_buffers_lock_);
    if (track_buffers_map_.count(track_id) != 0) {
      for (auto& pair : track_buffers_map_[track_id]) {
        auto& buffer_info = pair.second;

        QMMF_INFO("%s track_id(%d): BufInfo: ion_fd(%d), vaddr(%p), size(%lu)",
                  __func__, track_id, buffer_info.ion_fd, buffer_info.vaddr,
                  buffer_info.size);

        UnmapBuffer(buffer_info);
      }
      track_buffers_map_.erase(track_id);
    }
  }

  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::StartVideoTracks(
    const std::unordered_set<uint32_t>& track_ids) {

  QMMF_DEBUG("%s Enter ", __func__);
  QMMF_KPI_BASE();
  std::lock_guard<std::mutex> lock(lock_);

  if (!CheckServiceStatus()) {
    return -ENODEV;
  }

  if (!CheckTrackIdsValid(track_ids)) {
    return -EINVAL;
  }

  assert(client_id_ > 0);
  auto ret = recorder_service_->StartVideoTracks(client_id_, track_ids);
  if (0 != ret) {
    QMMF_ERROR("%s StartVideoTracks failed!", __func__);
  } else {
    for (auto const& track : track_ids) {
      QMMF_KPI_ASYNC_BEGIN("FirstVidFrame", track);
    }
  }

  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::StopVideoTracks(
    const std::unordered_set<uint32_t>& track_ids) {

  QMMF_DEBUG("%s Enter ", __func__);
  QMMF_KPI_BASE();
  std::lock_guard<std::mutex> lock(lock_);

  if (!CheckServiceStatus()) {
    return -ENODEV;
  }

  if (!CheckTrackIdsValid(track_ids)) {
    return -EINVAL;
  }

  assert(client_id_ > 0);
  auto ret = recorder_service_->StopVideoTracks(client_id_, track_ids);
  if (0 != ret) {
    QMMF_ERROR("%s StopVideoTracks failed!", __func__);
  } else {
    for (auto const& track : track_ids) {
      QMMF_KPI_ASYNC_BEGIN("LastVidFrame", track);
    }
  }

  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::ReturnTrackBuffer(const uint32_t track_id,
                                           std::vector<BufferDescriptor>
                                           &buffers) {

  QMMF_DEBUG("%s Enter ", __func__);
  QMMF_VERBOSE("%s INPARAM: track_id[%u]", __func__, track_id);
  for (const BufferDescriptor& buffer : buffers)
    QMMF_VERBOSE("%s INPARAM: buffer[%s]", __func__,
                 buffer.ToString().c_str());
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }

  QMMF_KPI_ASYNC_END("VideoAppCB", track_id);
  uint32_t ret = 0;
  std::vector<BnBuffer> bn_buffers;

  for (auto const& buffer : buffers) {
    BnBuffer bn_buffer = {
      static_cast<int32_t>(buffer.buf_id), // ion_fd
      -1,                                  // ion_meta_fd
      -1,                                  // img_id
      buffer.size,                         // size
      buffer.timestamp,                    // timestamp
      buffer.seqnum,                       // seqnum
      buffer.buf_id,                       // buffer_id
      buffer.flags,                        // flags
      buffer.capacity                      // capacity
    };
    bn_buffers.push_back(bn_buffer);
  }
  assert(client_id_ > 0);
  ret = recorder_service_->ReturnTrackBuffer(client_id_, track_id, bn_buffers);
  if (ret != 0) {
    QMMF_ERROR("%s ReturnTrackBuffer failed: %d", __func__, ret);
  }
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::SetVideoTrackParam(const uint32_t track_id,
                                            VideoParam type,
                                            const void *param,
                                            size_t size) {

  QMMF_DEBUG("%s Enter ", __func__);
  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }

  if (track_cb_list_.count(track_id) == 0) {
    QMMF_ERROR("%s Invalid track_id(%d)!", __func__, track_id);
    return -EINVAL;
  }

  assert(client_id_ > 0);
  auto ret = recorder_service_->SetVideoTrackParam(client_id_, track_id,
      type, const_cast<void*>(param), size);
  if (0 != ret) {
    QMMF_ERROR("%s SetVideoTrackParam failed!", __func__);
  }
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::CaptureImage(
    const uint32_t camera_id,
    const ImageGroupType &pad_group,
    const SnapshotType type, const uint32_t n_burst,
    const std::vector<CameraMetadata> &meta, const ImageCaptureCb &cb) {
  QMMF_DEBUG("%s Enter ", __func__);
  QMMF_KPI_ASYNC_BEGIN("FirstCapImg", camera_id);

  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);
  auto ret = recorder_service_->CaptureImage(
      client_id_, camera_id, pad_group, type, n_burst, meta);
  if (0 != ret) {
    QMMF_ERROR("%s CaptureImage failed!", __func__);
  }
  image_capture_cb_ = cb;
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::CaptureImage(const uint32_t camera_id,
                                      const SnapshotType type,
                                      const uint32_t n_images,
                                      const std::vector<CameraMetadata> &meta,
                                      const ImageCaptureCb &cb) {

  QMMF_DEBUG("%s Enter ", __func__);
  QMMF_KPI_ASYNC_BEGIN("FirstCapImg", camera_id);

  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);
  auto ret = recorder_service_->CaptureImage(client_id_, camera_id, type,
                                             n_images, meta);
  if (0 != ret) {
    QMMF_ERROR("%s CaptureImage failed!", __func__);
  }
  image_capture_cb_ = cb;
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::ConfigImageCapture(const uint32_t camera_id,
                                            const uint32_t image_id,
                                            const ImageParam &param,
                                            const ImageExtraParam &xtraparam) {

  QMMF_DEBUG("%s Enter ", __func__);
  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);
  auto ret = recorder_service_->ConfigImageCapture(client_id_, camera_id,
                                                   image_id, param, xtraparam);
  if (0 != ret) {
    QMMF_ERROR("%s ConfigImageCapture failed!", __func__);
  }
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::CancelCaptureImage(const uint32_t camera_id,
                                            const uint32_t image_id,
                                            const bool cache) {

  QMMF_DEBUG("%s Enter ", __func__);
  QMMF_KPI_DETAIL();
  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);

  {
    std::lock_guard<std::mutex> lock(snapshot_buffers_lock_);

    for (auto& pair : snapshot_buffers_) {
      auto& buffer_info = pair.second;

      QMMF_INFO("%s Snapshot BufInfo: ion_fd(%d), vaddr(%p), size(%lu)", __func__,
              buffer_info.ion_fd, buffer_info.vaddr, buffer_info.size);

      UnmapBuffer(buffer_info);
    }

    snapshot_buffers_.clear();
  }

  auto ret = recorder_service_->CancelCaptureImage(client_id_, camera_id,
                                                   image_id, cache);
  if(0 != ret) {
    QMMF_ERROR("%s CancelCaptureImage failed!", __func__);
  }

  {
    std::lock_guard<std::mutex> l(snapshot_buffers_lock_);
    if (snapshot_buffers_.size() != 0) {
      for (auto& pair : snapshot_buffers_) {
        auto& buffer_info = pair.second;

        QMMF_INFO("%s Snapshot BufInfo: ion_fd(%d), vaddr(%p), size(%lu)",
                  __func__, buffer_info.ion_fd, buffer_info.vaddr,
                  buffer_info.size);

        UnmapBuffer(buffer_info);
      }
      snapshot_buffers_.clear();
    }
  }

  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::ReturnImageCaptureBuffer(const uint32_t camera_id,
                                                  const BufferDescriptor
                                                      &buffer) {

  QMMF_DEBUG("%s Enter ", __func__);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }

  QMMF_DEBUG("%s Returning buf_id(%d) back to service!", __func__,
      buffer.buf_id);
  assert(client_id_ > 0);
  auto ret = recorder_service_->ReturnImageCaptureBuffer(client_id_, camera_id,
                                                         buffer.buf_id);
  if (0 != ret) {
      QMMF_ERROR("%s ReturnImageCaptureBuffer failed!", __func__);
  }
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::SetCameraParam(const uint32_t camera_id,
                                        const CameraMetadata &meta) {

  QMMF_DEBUG("%s Enter ", __func__);
  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);
  auto ret = recorder_service_->SetCameraParam(client_id_, camera_id, meta);
  if (0 != ret) {
    QMMF_ERROR("%s SetCameraParam failed!", __func__);
  }
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::GetCameraParam(const uint32_t camera_id,
                                        CameraMetadata &meta) {

  QMMF_DEBUG("%s Enter ", __func__);

  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);
  auto ret = recorder_service_->GetCameraParam(client_id_, camera_id, meta);
  if (0 != ret) {
    QMMF_ERROR("%s GetCameraParam failed!", __func__);
  }
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::SetCameraSessionParam(const uint32_t camera_id,
                                               const CameraMetadata &meta) {

  QMMF_DEBUG("%s Enter ", __func__);
  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);
  auto ret = recorder_service_->SetCameraSessionParam(client_id_, camera_id,
                                                      meta);
  if (0 != ret) {
    QMMF_ERROR("%s SetCameraSessionParam failed!", __func__);
  }
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::SetVHDR(const uint32_t camera_id,
                                 const int32_t mode) {

  QMMF_DEBUG("%s Enter ", __func__);

  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);
  auto ret = recorder_service_->SetVHDR(client_id_, camera_id, mode);
  if (0 != ret) {
    QMMF_ERROR("%s SetVHDR failed!", __func__);
  }
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::SetSHDR(const uint32_t camera_id,
                                 const bool enable) {

  QMMF_DEBUG("%s Enter ", __func__);

  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);
  auto ret = recorder_service_->SetSHDR(client_id_, camera_id, enable);
  if (0 != ret) {
    QMMF_ERROR("%s SetSHDR failed!", __func__);
  }
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::GetDefaultCaptureParam(const uint32_t camera_id,
                                                CameraMetadata &meta) {

  QMMF_DEBUG("%s Enter ", __func__);
  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);
  auto ret = recorder_service_->GetDefaultCaptureParam(client_id_,  camera_id,
                                                       meta);
  if (0 != ret) {
    QMMF_ERROR("%s GetDefaultCaptureParam failed!", __func__);
  }
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::GetCamStaticInfo(std::vector<CameraMetadata> &meta) {

  QMMF_DEBUG("%s Enter ", __func__);
  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);
  auto ret = recorder_service_->GetCamStaticInfo(client_id_, meta);
  if (0 != ret) {
    QMMF_ERROR("%s GetCamStaticInfo failed!", __func__);
  }
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::GetCameraCharacteristics(const uint32_t camera_id,
                                                  CameraMetadata &meta) {

  QMMF_DEBUG("%s: Enter ", __func__);
  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);
  auto ret = recorder_service_->GetCameraCharacteristics(client_id_,  camera_id,
                                                         meta);
  if (0 != ret) {
    QMMF_ERROR("%s GetCameraCharacteristics failed!", __func__);
  }
  QMMF_DEBUG("%s: Exit ", __func__);
  return ret;
}

status_t RecorderClient::GetFeatureCapabilities(FeatureCapabilityMap& capabilities) {
  QMMF_DEBUG("%s: Enter", __func__);
  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);
  auto ret = recorder_service_->GetFeatureCapabilities(client_id_, capabilities);
  if (0 != ret) {
    QMMF_ERROR("%s: GetFeatureCapabilities failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: GetFeatureCapabilities returned %zu entries, ret(%d)",
            __func__, capabilities.size(), ret);

  // ── Debug: print all entries in the capability map ──────────────────────
  QMMF_INFO("%s: ---- FeatureCapabilityMap dump ----", __func__);
  for (const auto& [key, cap] : capabilities) {
    switch (cap.type) {
      case TYPE_BOOL:
        QMMF_INFO("%s:   key[%d] = bool(%s)",
                  __func__, static_cast<int>(key),
                  cap.bool_value ? "true" : "false");
        break;
      case TYPE_INT32:
        QMMF_INFO("%s:   key[%d] = int32(%d)",
                  __func__, static_cast<int>(key), cap.int_value);
        break;
      case TYPE_FLOAT:
        QMMF_INFO("%s:   key[%d] = float(%.2f)",
                  __func__, static_cast<int>(key), cap.float_value);
        break;
      default:
        QMMF_INFO("%s:   key[%d] = unknown type(%d)",
                  __func__, static_cast<int>(key),
                  static_cast<int>(cap.type));
        break;
    }
  }
  QMMF_INFO("%s: ---- end of FeatureCapabilityMap ----", __func__);
  // ────────────────────────────────────────────────────────────────────────

  QMMF_DEBUG("%s: Exit", __func__);
  return ret;
}

status_t RecorderClient::GetVendorTagDescriptor(std::shared_ptr<VendorTagDescriptor> &desc) {

  QMMF_DEBUG("%s Enter ", __func__);

  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);
  auto ret = recorder_service_->GetVendorTagDescriptor(desc);
  if (0 != ret) {
    QMMF_ERROR("%s GetVendorTagDescriptor failed!", __func__);
  }
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::GetOfflineParams(const OfflineCameraInputParams &in_params,
                                          OfflineCameraOutputParams &out_params) {
  QMMF_DEBUG("%s Enter ", __func__);
  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);

  auto ret = recorder_service_->GetOfflineParams(client_id_,
      in_params, out_params);
  if (0 != ret) {
    QMMF_ERROR("%s GetOfflineParams failed!", __func__);
  }

  QMMF_DEBUG("%s Exit", __func__);
  return ret;
}

status_t RecorderClient::CreateOfflineProcess(
                          const OfflineCameraCreateParams &params,
                          const OfflineCameraCb &cb) {

  QMMF_DEBUG("%s Enter ", __func__);
  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);

  if (nullptr == cb) {
    QMMF_ERROR("%s: Error. Client callback is null.", __func__);
    return -EINVAL;
  }
  auto ret = recorder_service_->CreateOfflineProcess(client_id_, params);
  if (0 != ret) {
    QMMF_ERROR("%s CreateOfflineProcess failed!", __func__);
  }
  offline_proc_cb_ = cb;
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::ProcOfflineProcess(
                            const OfflineCameraProcessParams &params) {

  QMMF_DEBUG("%s Enter ", __func__);
  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);

  BnBuffer in_buf0 = {};
  BnBuffer in_buf1 = {};
  BnBuffer out_buf = {};
  in_buf0.ion_fd = in_buf1.ion_fd = out_buf.ion_fd = -1;

  if (!IsJpegBufPresent(params.in_buf_fd[0])) {
    in_buf0.ion_fd = params.in_buf_fd[0];
    offline_proc_buffers_.push_back(params.in_buf_fd[0]);
  }
  in_buf0.buffer_id = params.in_buf_fd[0];

  if (params.in_buf_fd[1] != -1) {
    if (!IsJpegBufPresent(params.in_buf_fd[1])) {
      in_buf1.ion_fd = params.in_buf_fd[1];
      offline_proc_buffers_.push_back(params.in_buf_fd[1]);
    }
  }
  in_buf1.buffer_id = params.in_buf_fd[1];

  if (!IsJpegBufPresent(params.out_buf_fd)) {
    out_buf.ion_fd = params.out_buf_fd;
    offline_proc_buffers_.push_back(params.out_buf_fd);
  }
  out_buf.buffer_id = params.out_buf_fd;

  auto ret = recorder_service_->ProcOfflineProcess(client_id_,
                                                  in_buf0,
                                                  in_buf1,
                                                  out_buf,
                                                  params.meta);
  if (0 != ret) {
    QMMF_ERROR("%s ProcOfflineProcess failed!", __func__);
  }
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

status_t RecorderClient::DestroyOfflineProcess() {

  QMMF_DEBUG("%s Enter ", __func__);
  std::lock_guard<std::mutex> lock(lock_);
  if (!CheckServiceStatus()) {
    return -ENODEV;
  }
  assert(client_id_ > 0);
  offline_proc_buffers_.clear();
  auto ret = recorder_service_->DestroyOfflineProcess(client_id_);
  if (0 != ret) {
    QMMF_ERROR("%s DestroyOfflineProcess failed!", __func__);
  }
  QMMF_DEBUG("%s Exit ", __func__);
  return ret;
}

bool RecorderClient::IsJpegBufPresent(const int32_t& buf_fd) {
  bool found = false;
  for ( auto fd : offline_proc_buffers_) {
    if (buf_fd == fd) {
      found = true;
      break;
    }
  }

  return found;
}

#ifdef USE_LIBGBM
void RecorderClient::ImportBuffer(int32_t fd, int32_t metafd,
                                  const BufferMeta& meta) {

  std::lock_guard<std::mutex> lock(gbm_lock_);
  if (gbm_buffers_map_.count(fd) != 0) {
    // Already imported fd and metafd.
    return;
  } else if (metafd == -1) {
    // The metadata FD is missing, do not import.
    return;
  }

  uint32_t width = meta.planes[0].width;
  uint32_t height = meta.planes[0].height;
  uint32_t format = 0;

  switch (meta.format) {
    case BufferFormat::kRAW10:
      format = GBM_FORMAT_RAW10;
      break;
    case BufferFormat::kRAW12:
      format = GBM_FORMAT_RAW12;
      break;
    case BufferFormat::kRAW16:
      format = GBM_FORMAT_RAW16;
      break;
    case BufferFormat::kNV12:
      format = GBM_FORMAT_NV12;
      break;
    case BufferFormat::kNV12FLEX:
      if (meta.n_frames == 2)
        format = GBM_FORMAT_NV12_FLEX_2_BATCH;
      else if (meta.n_frames == 4)
        format = GBM_FORMAT_NV12_FLEX_4_BATCH;
      else if (meta.n_frames == 8)
        format = GBM_FORMAT_NV12_FLEX_8_BATCH;
      else if (meta.n_frames == 16)
        format = GBM_FORMAT_NV12_FLEX;
      break;
    case BufferFormat::kNV21:
      format = GBM_FORMAT_NV21_ZSL;
      break;
    case BufferFormat::kNV16:
      format = GBM_FORMAT_NV16;
      break;
    case BufferFormat::kBLOB:
      format = GBM_FORMAT_BLOB;
      width  = meta.planes[0].size;
      height = 1;
      break;
    case BufferFormat::kNV12UBWC:
      format = GBM_FORMAT_YCbCr_420_SP_VENUS_UBWC;
      break;
    case BufferFormat::kNV12UBWCFLEX:
      if (meta.n_frames == 2)
        format = GBM_FORMAT_NV12_UBWC_FLEX_2_BATCH;
      else if (meta.n_frames == 4)
        format = GBM_FORMAT_NV12_UBWC_FLEX_4_BATCH;
      else if (meta.n_frames == 8)
        format = GBM_FORMAT_NV12_UBWC_FLEX_8_BATCH;
      else if (meta.n_frames == 16)
        format = GBM_FORMAT_NV12_UBWC_FLEX;
      break;
    case BufferFormat::kP010:
      format = GBM_FORMAT_YCbCr_420_P010_VENUS;
      break;
    case BufferFormat::kP010FLEX:
      if (meta.n_frames == 2)
        format = GBM_FORMAT_YCbCr_420_P010_FLEX_2_BATCH;
      else if (meta.n_frames == 4)
        format = GBM_FORMAT_YCbCr_420_P010_FLEX_4_BATCH;
      else if (meta.n_frames == 8)
        format = GBM_FORMAT_YCbCr_420_P010_FLEX_8_BATCH;
      else if (meta.n_frames == 16)
        format = GBM_FORMAT_YCbCr_420_P010_FLEX;
      break;
    case BufferFormat::kTP10UBWC:
      format = GBM_FORMAT_YCbCr_420_TP10_UBWC;
      break;
    case BufferFormat::kTP10UBWCFLEX:
      if (meta.n_frames == 2)
        format = GBM_FORMAT_YCbCr_420_TP10_UBWC_FLEX_2_BATCH;
      else if (meta.n_frames == 4)
        format = GBM_FORMAT_YCbCr_420_TP10_UBWC_FLEX_4_BATCH;
      else if (meta.n_frames == 8)
        format = GBM_FORMAT_YCbCr_420_TP10_UBWC_FLEX_8_BATCH;
      else if (meta.n_frames == 16)
        format = GBM_FORMAT_YCbCr_420_TP10_UBWC_FLEX;
      break;
    case BufferFormat::kYUY2:
      format = GBM_FORMAT_YCrCb_422_I;
      break;
    case BufferFormat::kUYVY:
      format = GBM_FORMAT_UYVY;
      break;
    case BufferFormat::kNV12HEIF:
      format = GBM_FORMAT_NV12_HEIF;
      break;
    case BufferFormat::kP010HEIF:
      format = GBM_FORMAT_YCbCr_420_P010_512;
      break;
    default:
      format = GBM_FORMAT_NOT_DEFIEND;
  }

  gbm_buf_info bufinfo = { fd, metafd, width , height, format };

  auto bo = gbm_bo_import_(gbm_device_, GBM_BO_IMPORT_GBM_BUF_TYPE, &bufinfo, 0);
  if (bo == nullptr) {
    QMMF_WARN("%s: gbm bo import failed", __func__);
    return;
  }

  gbm_buffers_map_.emplace(fd, bo);
}

void RecorderClient::ReleaseBuffer(int32_t& fd, int32_t& meta_fd) {

  std::lock_guard<std::mutex> lock(gbm_lock_);
  if (gbm_buffers_map_.count(fd) == 0) {
    QMMF_WARN("%s Buffer is already released or never imported", __func__);
    return;
  }

  gbm_bo_destroy_(gbm_buffers_map_[fd]);
  gbm_buffers_map_.erase(fd);

  uint32_t duplicated = 0;

#ifdef GBM_PERFORM_GET_FD_WITH_NEW
  gbm_perform_(GBM_PERFORM_GET_FD_WITH_NEW, &duplicated);
#endif // GBM_PERFORM_GET_FD_WITH_NEW

  if (duplicated) {
    // FD and meta FD are opened by Binder and we have to closed them ideally.
    // But previous implementation of gbm_bo_destroy close even if FD is open by
    // someone else and FD is imported in GBM. This issud is fixed in newer
    // implementation of GBM and we have to close both FD and Meta FD to avoid
    // leak. Duplicated Flag show which version of GBM is used. If flag is not
    // set GBM exposes original FD and gbm_bo_destroy free original and
    // imported FD automatically.
    close(fd);
    close(meta_fd);
  }

  fd = -1;
  meta_fd = -1;
}
#endif // USE_LIBGBM

status_t RecorderClient::MapBuffer(BufferInfo& info, const BufferMeta& meta) {

  QMMF_DEBUG("%s Enter ", __func__);
  void* vaddr = nullptr;
  assert(ion_device_ > 0);

  vaddr = mmap(NULL, info.size, PROT_READ | PROT_WRITE, MAP_SHARED,
               info.ion_fd, 0);
  if (vaddr == MAP_FAILED) {
    QMMF_ERROR("%s Failed to map ion_fd %d : %d[%s]!", __func__, info.ion_fd,
        -errno, strerror(errno));
    return -ENOMEM;
  }

#if TARGET_ION_ABI_VERSION >= 2
  struct dma_buf_sync sync;
  sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_RW;

  if (ioctl(info.ion_fd, DMA_BUF_IOCTL_SYNC, &sync) != 0) {
    QMMF_ERROR("%s: DMA SYNC START failed!", __func__);
  }
#endif
  info.vaddr = vaddr;

#ifdef USE_LIBGBM
  ImportBuffer(info.ion_fd, info.ion_meta_fd, meta);
#endif // USE_LIBGBM

  QMMF_DEBUG("%s Exit ", __func__);
  return 0;
}

void RecorderClient::UnmapBuffer(BufferInfo& info) {

  QMMF_DEBUG("%s Enter ", __func__);
  assert(ion_device_ > 0);

  if (info.vaddr == nullptr) {
    QMMF_WARN("%s Buffer is not mapped", __func__);
    return;
  }

#if TARGET_ION_ABI_VERSION >= 2
  struct dma_buf_sync sync;
  sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_RW;

  if (ioctl(info.ion_fd, DMA_BUF_IOCTL_SYNC, &sync) != 0) {
    QMMF_ERROR("%s: DMA SYNC END failed!", __func__);
  }
#endif

  if (munmap(info.vaddr, info.size) < 0) {
    QMMF_ERROR("%s() unable to unmap buffer[%d]: %d[%s]", __func__,
                info.ion_fd, errno, strerror(errno));
    return;
  }
  info.vaddr = nullptr;

#ifdef USE_LIBGBM
  ReleaseBuffer(info.ion_fd, info.ion_meta_fd);
#else
  if (info.ion_fd >= 0) {
    close(info.ion_fd);
    info.ion_fd = -1;
  }

  if (info.ion_meta_fd >= 0) {
    close(info.ion_meta_fd);
    info.ion_meta_fd = -1;
  }
#endif

  QMMF_DEBUG("%s Exit ", __func__);
  return;
}

bool RecorderClient::CheckServiceStatus() {

  if (nullptr == recorder_service_.get()) {
    QMMF_WARN("%s Not connected to Recorder service!", __func__);
    return false;
  }
  return true;
}

bool RecorderClient::CheckTrackIdsValid(
    const std::unordered_set<uint32_t>& track_ids) {

  for (auto track_id : track_ids) {
    if (track_cb_list_.count(track_id) == 0) {
      QMMF_ERROR("%s Invalid track_id(%d)!", __func__, track_id);
      return false;
    }
  }

  return true;
}

void RecorderClient::ServiceDeathHandler() {
  QMMF_INFO("%s Enter ", __func__);

  std::lock_guard<std::mutex> lock(lock_);
  //Clear all pending buffers.
  {
    std::lock_guard<std::mutex> l(track_buffers_lock_);
    for (auto& iter : track_buffers_map_) {
      uint32_t track_id = iter.first;
      BufferInfoMap& info_map = iter.second;

      for (auto& it : info_map) {
        BufferInfo& buffer_info = it.second;

        QMMF_INFO("%s track_id(%d): BufInfo: ion_fd(%d), vaddr(%p), size(%lu)",
                  __func__, track_id, buffer_info.ion_fd,
                  buffer_info.vaddr, buffer_info.size);

        UnmapBuffer(buffer_info);
      }
    }
    track_buffers_map_.clear();
  }

  {
    std::lock_guard<std::mutex> l(snapshot_buffers_lock_);
    for (auto& it : snapshot_buffers_) {
      auto& buffer_info = it.second;

      QMMF_INFO("%s Snapshot BufInfo: ion_fd(%d), vaddr(%p), size(%lu)",
                __func__, buffer_info.ion_fd,
                buffer_info.vaddr, buffer_info.size);

      UnmapBuffer(buffer_info);
    }
    snapshot_buffers_.clear();
  }

#if HAVE_BINDER
  recorder_service_->asBinder(recorder_service_)->
      unlinkToDeath(death_notifier_);

  recorder_service_.clear();
  recorder_service_ = nullptr;

  death_notifier_.clear();
  death_notifier_ = nullptr;
#else
  recorder_service_.reset();
  death_notifier_.reset();
#endif // HAVE_BINDER

  track_cb_list_.clear();

  image_capture_cb_ = nullptr;
  metadata_cb_ = nullptr;
  offline_proc_cb_ = nullptr;

  if (ion_device_ > 0) {
    close(ion_device_);
    ion_device_ = -1;
  }
  client_id_ = 0;

  if (recorder_cb_.event_cb != nullptr) {
    recorder_cb_.event_cb(EventType::kServerDied, nullptr, 0);
  }
  QMMF_INFO("%s Exit ", __func__);
}

#ifndef HAVE_BINDER
void RecorderClient::NotifyServerDeath() {
  std::unique_lock<std::mutex> lock(disconnect_lock_);
  std::chrono::nanoseconds wait_time(kWaitDelay);
  // Waiting for 2 secs to see if the socket gracefully closed during Disconnect
  auto ret = wait_for_disconnect_.WaitFor(lock, wait_time);
  if (ret != 0) {
    QMMF_ERROR("%s: Wait for disconnect timed out! Server has died!", __func__);
    if (nullptr == death_notifier_.get()) {
      death_notifier_->ServerDied();
    }
  } else {
    QMMF_INFO("%s: Server is alive, nop!", __func__);
  }
}
#endif // !HAVE_BINDER

void RecorderClient::NotifyRecorderEvent(EventType event, void *payload,
                                         size_t size) {

  QMMF_DEBUG("%s Enter ", __func__);
  bool notify = true;

  if (REMAP_ALL_BUFFERS == static_cast<uint32_t>(event)) {
    for (auto& it : track_buffers_map_) {
      auto& track_id = it.first;
      BufferInfoMap& info_map = it.second;

      for (auto& pair : info_map) {
        UnmapBuffer(pair.second);
      }

      track_buffers_map_.erase(track_id);
    }
    // This is a internal event, won't be transmitted to client.
    notify = false;
  }

  if (notify && (recorder_cb_.event_cb != nullptr)) {
    recorder_cb_.event_cb(event, payload, size);
  }
  QMMF_DEBUG("%s Exit ", __func__);
}

void RecorderClient::NotifySnapshotData(uint32_t camera_id, uint32_t imgcount,
                                        BnBuffer& bn_buffer, BufferMeta& meta) {

  QMMF_DEBUG("%s Enter ", __func__);

  assert(image_capture_cb_ != nullptr);

  bool is_mapped = false;
  BufferInfo buffer_info {};

  // Check if ION buffer is already imported and mapped, if it is then get
  // buffer info from map.
  {
    std::lock_guard<std::mutex> l(snapshot_buffers_lock_);
    if (snapshot_buffers_.count(bn_buffer.buffer_id) != 0) {
      buffer_info = snapshot_buffers_[bn_buffer.buffer_id];
      bn_buffer.ion_fd = buffer_info.ion_fd;
      bn_buffer.ion_meta_fd = buffer_info.ion_meta_fd;
      is_mapped = true;

      QMMF_VERBOSE("%s Buffer is already mapped! buffer_id(%d):ion_fd(%d):"
          "vaddr(%p)",  __func__, bn_buffer.buffer_id,
          buffer_info.ion_fd, buffer_info.vaddr);
    }
  }

  if (!is_mapped) {
    buffer_info.ion_fd      = bn_buffer.ion_fd;
    buffer_info.ion_meta_fd = bn_buffer.ion_meta_fd;
    buffer_info.size        = bn_buffer.capacity;

    auto ret = MapBuffer(buffer_info, meta);
    if (0 != ret) {
      QMMF_ERROR("%s Failed to map buffer!", __func__);
      return;
    }
    {
      std::lock_guard<std::mutex> lock(snapshot_buffers_lock_);
      snapshot_buffers_.emplace(bn_buffer.buffer_id, buffer_info);
      QMMF_VERBOSE("%s BufInfo: ion_fd(%d), "
          "vaddr(%p), size(%lu)", __func__, buffer_info.ion_fd,
          buffer_info.vaddr, buffer_info.size);
    }
  }

  BufferDescriptor buffer {};
  buffer.img_id    = bn_buffer.img_id;
  buffer.data      = buffer_info.vaddr;
  buffer.size      = bn_buffer.size;
  buffer.timestamp = bn_buffer.timestamp;
  buffer.seqnum    = bn_buffer.seqnum;
  buffer.flags     = bn_buffer.flags;
  buffer.capacity  = bn_buffer.capacity;
  buffer.buf_id    = bn_buffer.buffer_id;
  buffer.fd        = bn_buffer.ion_fd;

  if (imgcount == 0) {
    QMMF_KPI_ASYNC_END("FirstCapImg", camera_id);
  } else {
    QMMF_KPI_ASYNC_END("SnapShot-Shot", camera_id);
  }

  QMMF_KPI_ASYNC_BEGIN("SnapShot-Shot", camera_id);

  image_capture_cb_(camera_id, imgcount, buffer, meta);
  QMMF_DEBUG("%s Exit ", __func__);
}

void RecorderClient::NotifyOfflineProcData(int32_t buf_fd,
                                           uint32_t out_size) {
  QMMF_DEBUG("%s Enter ", __func__);
  assert(offline_proc_cb_ != nullptr);
  offline_proc_cb_(buf_fd, out_size);
  QMMF_DEBUG("%s Exit ", __func__);
}

void RecorderClient::NotifyVideoTrackData(uint32_t track_id,
                                          std::vector<BnBuffer> &bn_buffers,
                                          std::vector<BufferMeta> &metas) {

  QMMF_DEBUG("%s Enter track_id=%d", __func__, track_id);

  std::vector<BufferDescriptor> track_buffers;
  for (uint32_t idx = 0; idx < bn_buffers.size(); ++idx) {
    BnBuffer& bn_buffer = bn_buffers[idx];

    bool is_mapped = false;
    BufferInfo buffer_info {};

    // Check if ION buffer is already imported and mapped, if it is then get
    // buffer info from map.
    {
      std::lock_guard<std::mutex> l(track_buffers_lock_);
      if (track_buffers_map_.count(track_id) != 0) {
        auto& info_map = track_buffers_map_[track_id];

        if (info_map.count(bn_buffer.buffer_id) != 0) {
          buffer_info = info_map[bn_buffer.buffer_id];

          bn_buffer.ion_fd = buffer_info.ion_fd;
          bn_buffer.ion_meta_fd = buffer_info.ion_meta_fd;
          is_mapped = true;

          QMMF_VERBOSE("%s Buffer is already mapped! buffer_id(%d):ion_fd(%d):"
              "vaddr(%p)",  __func__, bn_buffer.buffer_id,
              buffer_info.ion_fd, buffer_info.vaddr);
        }
      } else {
        QMMF_KPI_ASYNC_END("FirstVidFrame", track_id);
      }
    }
    if (!is_mapped) {
      buffer_info.ion_fd      = bn_buffer.ion_fd;
      buffer_info.ion_meta_fd = bn_buffer.ion_meta_fd;
      buffer_info.size        = bn_buffer.capacity;

      auto ret = MapBuffer(buffer_info, metas[idx]);
      if (0 != ret) {
        QMMF_ERROR("%s Failed to map buffer!", __func__);
        return;
      }

      QMMF_VERBOSE("%s track_id(%d): BufInfo: ion_fd(%d), "
          "vaddr(%p), size(%lu)", __func__, track_id, buffer_info.ion_fd,
           buffer_info.vaddr, buffer_info.size);

      // Update existing entry or add new one.
      std::lock_guard<std::mutex> l(track_buffers_lock_);
      BufferInfoMap& buffer_info_map = track_buffers_map_[track_id];
      buffer_info_map.emplace(bn_buffer.buffer_id, buffer_info);

      QMMF_VERBOSE("%s track_buffers_map_.size = %ld", __func__,
          track_buffers_map_.size());

      for (auto const& iter : track_buffers_map_) {
        QMMF_VERBOSE("%s track_id(%u): BufInfoMap size = %ld", __func__,
            iter.first, iter.second.size());

        for (auto const& it : iter.second) {
          QMMF_VERBOSE("%s BufInfo: key(%d), ion_fd(%d), vaddr(%p)",
              __func__, it.first, it.second.ion_fd, it.second.vaddr);
        }
      }
    }

    BufferDescriptor buffer {};
    buffer.data      = buffer_info.vaddr;
    buffer.size      = bn_buffer.size;
    buffer.timestamp = bn_buffer.timestamp;
    buffer.seqnum    = bn_buffer.seqnum;
    buffer.flags     = bn_buffer.flags;
    buffer.buf_id    = bn_buffer.buffer_id;
    buffer.capacity  = bn_buffer.capacity;
    buffer.fd        = buffer_info.ion_fd;
    track_buffers.push_back(buffer);
  }
  QMMF_DEBUG("%s Buffer Prepared for Callback track_id=%d", __func__, track_id);

  // Get the handle to track callbacks.
  std::unique_lock<std::mutex> l(track_cb_lock_);
  if (track_cb_list_.count(track_id) != 0) {
    TrackCb callbacks = track_cb_list_[track_id];
    l.unlock();

    QMMF_KPI_ASYNC_BEGIN("VideoAppCB", track_id);
    callbacks.data_cb(track_id, track_buffers, metas);
  } else {
    QMMF_ERROR("%s Track(%u) has not callback!", __func__, track_id);
  }
  QMMF_DEBUG("%s Exit ", __func__);
}

void RecorderClient::NotifyVideoTrackEvent(uint32_t track_id,
                                           EventType event_type,
                                           void *event_data,
                                           size_t event_data_size) {
  QMMF_DEBUG("%s Enter ", __func__);
  QMMF_VERBOSE("%s Track(%u): Received event type = %d", __func__, track_id,
    (int32_t) event_type);

  // Get the handle to track callbacks.
  std::unique_lock<std::mutex> l(track_cb_lock_);
  if (track_cb_list_.count(track_id) != 0) {
    TrackCb callbacks = track_cb_list_[track_id];
    l.unlock();

    callbacks.event_cb(track_id, event_type, event_data, event_data_size);
  } else {
    QMMF_ERROR("%s Track(%u) has not callback!", __func__, track_id);
  }
  QMMF_DEBUG("%s Exit ", __func__);
}

void RecorderClient::NotifyCameraResult(uint32_t camera_id,
                                        const CameraMetadata &result) {
  if (nullptr != metadata_cb_) {
    metadata_cb_(camera_id, result);
  } else {
    QMMF_ERROR("%s No client registered result callback!\n", __func__);
  }
}

#ifdef HAVE_BINDER
//Binder Proxy implementation of IRecoderService.
class BpRecorderService: public BpInterface<IRecorderService> {
 public:
  BpRecorderService(const sp<IBinder>& impl)
  : BpInterface<IRecorderService>(impl) {}

  status_t Connect(const sp<IRecorderServiceCallback>& service_cb,
                   uint32_t* client_id) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    //Register service callback to get callbacks from recorder service.
    //eg : JPEG buffer, Tracks elementry buffers, Recorder/Track status
    //callbacks etc.
    data.writeStrongBinder(IInterface::asBinder(service_cb));
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                            RECORDER_CONNECT), data, &reply);
    *client_id = reply.readUint32();
    return reply.readInt32();
  }

  status_t Disconnect(const uint32_t client_id) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                            RECORDER_DISCONNECT), data, &reply);
    return reply.readInt32();
  }

  status_t StartCamera(const uint32_t client_id, const uint32_t camera_id,
                       const float framerate,
                       const CameraExtraParam& extra_param,
                       bool enable_result_cb) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(camera_id);
    data.writeFloat(framerate);
    data.writeUint32(enable_result_cb ? 1 : 0);
    uint32_t extra_param_size = extra_param.Size();
    data.writeUint32(extra_param_size);
    const void *extra_data = extra_param.GetAndLock();
    android::Parcel::WritableBlob extra_blob;
    data.writeBlob(extra_param_size, false, &extra_blob);
    memset(extra_blob.data(), 0x0, extra_param_size);
    memcpy(extra_blob.data(), extra_data, extra_param_size);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                            RECORDER_START_CAMERA), data, &reply);
    extra_param.ReturnAndUnlock(extra_data);
    extra_blob.release();
    return reply.readInt32();
  }

  status_t StopCamera(const uint32_t client_id, const uint32_t camera_id) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(camera_id);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                            RECORDER_STOP_CAMERA), data, &reply);
    return reply.readInt32();
  }

  status_t CreateVideoTrack(const uint32_t client_id,
                            const uint32_t track_id,
                            const VideoTrackParam& params,
                            const VideoExtraParam& xtraparam) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(track_id);
    uint32_t param_size = sizeof params;
    data.writeUint32(param_size);
    android::Parcel::WritableBlob blob;
    data.writeBlob(param_size, false, &blob);
    memset(blob.data(), 0x0, param_size);
    memcpy(blob.data(), &params, param_size);
    uint32_t xtraparam_size = xtraparam.Size();
    data.writeUint32(xtraparam_size);
    const void *extra_data = xtraparam.GetAndLock();
    android::Parcel::WritableBlob extra_blob;
    data.writeBlob(xtraparam_size, false, &extra_blob);
    memset(extra_blob.data(), 0x0, xtraparam_size);
    memcpy(extra_blob.data(), extra_data, xtraparam_size);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
        RECORDER_CREATE_VIDEOTRACK), data, &reply);
    xtraparam.ReturnAndUnlock(extra_data);
    extra_blob.release();
    blob.release();
    return reply.readInt32();
  }

  status_t DeleteVideoTrack(const uint32_t client_id,
                            const uint32_t track_id) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(track_id);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                      RECORDER_DELETE_VIDEOTRACK), data, &reply);
    return reply.readInt32();
  }

  status_t StartVideoTracks(const uint32_t client_id,
                            const std::unordered_set<uint32_t>& track_ids) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(track_ids.size());
    for (auto& id : track_ids) {
      data.writeUint32(id);
    }
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
        RECORDER_START_VIDEOTRACKS), data, &reply);
    return reply.readInt32();
  }

  status_t StopVideoTracks(const uint32_t client_id,
                           const std::unordered_set<uint32_t>& track_ids) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(track_ids.size());
    for (auto& id : track_ids) {
      data.writeUint32(id);
    }
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
        RECORDER_STOP_VIDEOTRACKS), data, &reply);
    return reply.readInt32();
  }

  status_t ReturnTrackBuffer(const uint32_t client_id,
                             const uint32_t track_id,
                             std::vector<BnBuffer> &buffers) {

    QMMF_DEBUG("%s Enter", __func__);
    QMMF_VERBOSE("%s INPARAM: track_id[%u]", __func__, track_id);
    for (const BnBuffer& buffer : buffers) {
      QMMF_VERBOSE("%s INPARAM: buffers[%s]", __func__,
          buffer.ToString().c_str());
    }

    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(track_id);
    if (track_id < 100) {
      uint32_t size = buffers.size();
      assert(size > 0);
      data.writeUint32(size);
      // TODO: combine all BnBuffers together in single blob
      for (uint32_t i = 0; i < size; i++) {
        uint32_t param_size = sizeof (BnBuffer);
        data.writeUint32(param_size);
        android::Parcel::WritableBlob blob;
        data.writeBlob(param_size, false, &blob);
        memset(blob.data(), 0x0, param_size);
        memcpy(blob.data(), reinterpret_cast<void*>(&buffers[i]), param_size);
      }
    } else {
      data.writeInt32(static_cast<int32_t>(buffers.size()));
      for (const BnBuffer& buffer : buffers) {
        buffer.ToParcel(&data, false);
      }
    }

    remote()->transact(
        uint32_t(QMMF_RECORDER_SERVICE_CMDS::RECORDER_RETURN_TRACKBUFFER),
        data, &reply, IBinder::FLAG_ONEWAY);

    return 0;
  }

  status_t SetVideoTrackParam(const uint32_t client_id,
                              const uint32_t track_id,
                              VideoParam type,
                              void *param, size_t size) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(track_id);
    data.writeUint32(static_cast<uint32_t>(type));
    data.writeUint32(size);
    android::Parcel::WritableBlob blob;
    data.writeBlob(size, false, &blob);
    memcpy(blob.data(), reinterpret_cast<void*>(param), size);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                            RECORDER_SET_VIDEOTRACK_PARAMS), data, &reply);
    blob.release();
    return reply.readInt32();
  }

  status_t
  CaptureImage(const uint32_t client_id, const uint32_t camera_id,
               const ImageGroupType &pad_group,
               const SnapshotType type, const uint32_t n_burst,
               const std::vector<CameraMetadata> &meta) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(camera_id);
    data.writeUint32(pad_group.size());

    for (const auto &group : pad_group) {
      data.writeUint32(group.size());
      for (const auto &pad : group) {
        data.writeUint32(pad);
        QMMF_ERROR("%s pad = %d", __func__, pad);
      }
    }

    data.writeUint32(static_cast<uint32_t>(type));
    data.writeUint32(n_burst);
    data.writeUint32(meta.size());
    for (uint8_t i = 0; i < meta.size(); ++i) {
      meta[i].writeToParcel(&data);
    }

    remote()->transact(
        uint32_t(QMMF_RECORDER_SERVICE_CMDS::RECORDER_DYNAMIC_CAPTURE_IMAGE),
        data, &reply);
    return reply.readInt32();
  }

  status_t CaptureImage(const uint32_t client_id, const uint32_t camera_id,
                        const SnapshotType type, const uint32_t n_images,
                        const std::vector<CameraMetadata> &meta) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(camera_id);
    data.writeUint32(static_cast<uint32_t>(type));
    data.writeUint32(n_images);
    data.writeUint32(meta.size());
    for (uint8_t i = 0; i < meta.size(); ++i) {
      meta[i].writeToParcel(&data);
    }
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
        RECORDER_CAPTURE_IMAGE), data, &reply);
    return reply.readInt32();
  }

  status_t ConfigImageCapture(const uint32_t client_id,
                              const uint32_t camera_id,
                              const uint32_t image_id,
                              const ImageParam &param,
                              const ImageExtraParam &xtraparam) {

    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(camera_id);
    data.writeUint32(image_id);
    uint32_t param_size = sizeof param;
    data.writeUint32(param_size);
    android::Parcel::WritableBlob blob;
    data.writeBlob(param_size, false, &blob);
    memcpy(blob.data(), &param, param_size);
    param_size = xtraparam.Size();
    data.writeUint32(param_size);
    const void *config_data = xtraparam.GetAndLock();
    android::Parcel::WritableBlob config_blob;
    data.writeBlob(param_size, false, &config_blob);
    memcpy(config_blob.data(), config_data, param_size);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
        RECORDER_CONFIG_IMAGECAPTURE), data, &reply);
    xtraparam.ReturnAndUnlock(config_data);
    blob.release();
    config_blob.release();
    return reply.readInt32();
  }

  status_t CancelCaptureImage(const uint32_t client_id,
                              const uint32_t camera_id,
                              const uint32_t image_id,
                              const bool cache) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(camera_id);
    data.writeUint32(image_id);
    data.writeUint32(cache);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                       RECORDER_CANCEL_IMAGECAPTURE), data, &reply);
    return reply.readInt32();
  }

  status_t ReturnImageCaptureBuffer(const uint32_t client_id,
                                    const uint32_t camera_id,
                                    const int32_t buffer_id) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(camera_id);
    data.writeUint32(buffer_id);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                       RECORDER_RETURN_IMAGECAPTURE_BUFFER), data, &reply);
    return reply.readInt32();
  }

  status_t SetCameraParam(const uint32_t client_id,
                          const uint32_t camera_id,
                          const CameraMetadata &meta) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(camera_id);
    meta.writeToParcel(&data);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                       RECORDER_SET_CAMERA_PARAMS), data, &reply);
    return reply.readInt32();
  }

  status_t GetCameraParam(const uint32_t client_id,
                          const uint32_t camera_id,
                          CameraMetadata &meta) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(camera_id);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                                RECORDER_GET_CAMERA_PARAMS), data, &reply);
    auto ret = reply.readInt32();
    if (0 == ret) {
      ret = meta.readFromParcel(&reply);
    }
    return ret;
  }

  status_t SetCameraSessionParam(const uint32_t client_id,
                                 const uint32_t camera_id,
                                 const CameraMetadata &meta) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(camera_id);
    meta.writeToParcel(&data);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                       RECORDER_SET_CAMERA_SESSION_PARAMS), data, &reply);
    return reply.readInt32();
  }

  status_t SetSHDR(const uint32_t client_id,
                   const uint32_t camera_id,
                   const bool enable) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(camera_id);
    data.writeInt32(enable);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
        RECORDER_SET_SHDR), data, &reply);
    return reply.readInt32();
  }

  status_t SetVHDR(const uint32_t client_id,
                   const uint32_t camera_id,
                   const int32_t mode) {
    // Dead code — VHDR not supported on this target (binder/non-QLI build)
    return 0;
  }

  status_t GetDefaultCaptureParam(const uint32_t client_id,
                                  const uint32_t camera_id,
                                  CameraMetadata &meta) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(camera_id);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                                RECORDER_GET_DEFAULT_CAPTURE_PARAMS), data,
                                &reply);
    auto ret = reply.readInt32();
    if (0 == ret) {
      ret = meta.readFromParcel(&reply);
    }
    return ret;
  }

  status_t GetCamStaticInfo(const uint32_t client_id,
                            std::vector<CameraMetadata> &meta) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                                RECORDER_GET_STATIC_CAMERA_INFO), data,
                                &reply);
    auto ret = reply.readInt32();
    if (0 == ret) {
      uint32_t meta_size;
      reply.readUint32(&meta_size);
      for (uint32_t i = 0; i < meta_size; ++i) {
        CameraMetadata caps;
        camera_metadata_t *m = nullptr;
        ret = caps.readFromParcel(reply, &m);
        if ((0 != ret) || (nullptr == m)) {
          QMMF_ERROR("%s: Metadata parcel read failed: %d meta(%p)",
              __func__, ret, m);
          return ret;
        }
        caps.clear();
        caps.append(m);
        meta.push_back(caps);
        //We need to release this memory as meta.append() makes copy of this memory
        free(m);
      }
    }
    return ret;
  }

  status_t GetFeatureCapabilities(const uint32_t client_id,
                                  FeatureCapabilityMap& capabilities) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                                RECORDER_GET_FEATURE_CAPABILITIES), data, &reply);
    auto ret = reply.readInt32();
    if (NO_ERROR != ret) {
      return ret;
    }

    uint32_t capabilities_size = 0;
    reply.readUint32(&capabilities_size);
    capabilities.clear();
    for (uint32_t i = 0; i < capabilities_size; ++i) {
      int32_t key_int = 0;
      int32_t type_int = 0;
      reply.readInt32(&key_int);
      reply.readInt32(&type_int);

      CameraFeatureCapability cap;
      cap.type = static_cast<FeatureValueType>(type_int);
      switch (cap.type) {
        case TYPE_BOOL: {
          int32_t value = 0;
          reply.readInt32(&value);
          cap.bool_value = (value != 0);
          break;
        }
        case TYPE_INT32: {
          int32_t value = 0;
          reply.readInt32(&value);
          cap.int_value = value;
          break;
        }
        case TYPE_FLOAT: {
          float value = 0.0f;
          reply.readFloat(&value);
          cap.float_value = value;
          break;
        }
        default:
          QMMF_ERROR("%s: Unsupported capability type(%d)", __func__, type_int);
          return BAD_VALUE;
      }

      capabilities[static_cast<CameraFeatureKey>(key_int)] = cap;
    }
    return ret;

  }

  status_t GetCameraCharacteristics(const uint32_t client_id,
                                    const uint32_t camera_id,
                                    CameraMetadata &meta) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);
    data.writeUint32(camera_id);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                                RECORDER_GET_CAMERA_CHARACTERISTICS), data,
                                &reply);
    auto ret = reply.readInt32();
    if (0 == ret) {
      ret = meta.readFromParcel(&reply);
    }
    return ret;
  }

  status_t GetVendorTagDescriptor(std::shared_ptr<VendorTagDescriptor> &desc) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
                                RECORDER_GET_VENDOR_TAG_DESCRIPTOR), data, &reply);
    auto ret = reply.readInt32();
    if (0 == ret) {
      ret = desc->readFromParcel(&reply);
    }
    return ret;
  }

  status_t GetOfflineParams(const uint32_t client_id,
                            const OfflineCameraInputParams &in_params,
                            OfflineCameraOutputParams &out_params) {
    Parcel data, reply;

    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);

    uint32_t in_params_size = sizeof (in_params);
    data.writeUint32(in_params_size);
    android::Parcel::WritableBlob blob;
    data.writeBlob(in_params_size, false, &blob);
    memcpy(blob.data(), &in_params, in_params_size);

    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
        RECORDER_GET_OFFLINE_PARAMS), data, &reply);

    auto ret = reply.readInt32();
    if (NO_ERROR == ret) {
      uint32_t out_params_size;
      reply.readUint32(&out_params_size);
      assert(out_params_size == sizeof(out_params));

      android::Parcel::ReadableBlob out_params_blob;
      reply.readBlob(out_params_size, &out_params_blob);
      memcpy(&out_params, out_params_blob.data(), out_params_size);
    }
    return ret;
  }

  status_t CreateOfflineProcess(const uint32_t client_id,
                             const OfflineCameraCreateParams &params) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);

    uint32_t param_size = sizeof (params) - sizeof(CameraMetadata) * 2;
    data.writeUint32(param_size);
    android::Parcel::WritableBlob blob;
    data.writeBlob(param_size, false, &blob);
    memcpy(blob.data(), &params, param_size);

    params.session_meta[0].writeToParcel(&data);
    params.session_meta[1].writeToParcel(&data);

    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
        RECORDER_CONFIGURE_OFFLINE_PROC), data, &reply);
    return reply.readInt32();
  }

  status_t ProcOfflineProcess(const uint32_t client_id,
                             const BnBuffer& in_buf0,
                             const BnBuffer& in_buf1,
                             const BnBuffer& out_buf,
                             const CameraMetadata& meta) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);

    // Input buffer
    bool present = (-1 == in_buf0.ion_fd) ? true : false;
    data.writeInt32(present);
    if (!present) {
      data.writeFileDescriptor(in_buf0.ion_fd);
    }
    data.writeInt32(in_buf0.buffer_id);

    present = (-1 == in_buf1.ion_fd) ? true : false;
    data.writeInt32(present);
    if (!present) {
      data.writeFileDescriptor(in_buf1.ion_fd);
    }
    data.writeInt32(in_buf1.buffer_id);

    // Output buffer
    present = (-1 == out_buf.ion_fd) ? true : false;
    data.writeInt32(present);
    if (!present) {
      data.writeFileDescriptor(out_buf.ion_fd);
    }
    data.writeInt32(out_buf.buffer_id);

    meta.writeToParcel(&data);
    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
        RECORDER_ENCODE_OFFLINE_PROC), data, &reply);
    return reply.readInt32();
  }

  status_t DestroyOfflineProcess(const uint32_t client_id) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderService::getInterfaceDescriptor());
    data.writeUint32(client_id);

    remote()->transact(uint32_t(QMMF_RECORDER_SERVICE_CMDS::
        RECORDER_DESTROY_OFFLINE_PROC), data, &reply);
    return reply.readInt32();
  }
};

IMPLEMENT_META_INTERFACE(RecorderService, QMMF_RECORDER_SERVICE_NAME);
#endif // HAVE_BINDER

ServiceCallbackHandler::ServiceCallbackHandler(RecorderClient* client)
    : client_(client) {
    QMMF_GET_LOG_LEVEL();
#ifndef HAVE_BINDER
    assert (qmmf_property_get != NULL);
#endif // HAVE BINDER
    QMMF_DEBUG("%s Enter ", __func__);
    QMMF_DEBUG("%s Exit ", __func__);
}

ServiceCallbackHandler::~ServiceCallbackHandler() {
    QMMF_DEBUG("%s Enter ", __func__);
    QMMF_DEBUG("%s Exit ", __func__);
}

#ifndef HAVE_BINDER
void ServiceCallbackHandler::NotifyServerDeath() {
  QMMF_DEBUG("%s Enter ", __func__);
  assert(client_ != nullptr);
  client_->NotifyServerDeath();
  QMMF_DEBUG("%s Exit ", __func__);
}
#endif // !HAVE_BINDER

void ServiceCallbackHandler::NotifyRecorderEvent(EventType event, void *payload,
                                                 size_t size) {
  QMMF_DEBUG("%s Enter ", __func__);
  assert(client_ != nullptr);
  client_->NotifyRecorderEvent(event, payload, size);
  QMMF_DEBUG("%s Exit ", __func__);
}

void ServiceCallbackHandler::NotifySnapshotData(uint32_t camera_id,
                                                uint32_t imgcount,
                                                BnBuffer& buffer,
                                                BufferMeta& meta) {
  assert(client_ != nullptr);
  client_->NotifySnapshotData(camera_id, imgcount, buffer, meta);
}

void ServiceCallbackHandler::NotifyOfflineProcData(int32_t buf_fd,
                                                   uint32_t out_size) {
  assert(client_ != nullptr);
  client_->NotifyOfflineProcData(buf_fd, out_size);
}


void ServiceCallbackHandler::NotifyVideoTrackData(uint32_t track_id,
                                                  std::vector<BnBuffer>&
                                                  bn_buffers,
                                                  std::vector<BufferMeta>&
                                                  metas) {

  QMMF_VERBOSE("%s Enter ", __func__);
  assert(client_ != nullptr);
  client_->NotifyVideoTrackData(track_id, bn_buffers, metas);
  QMMF_VERBOSE("%s Exit ", __func__);
}

void ServiceCallbackHandler::NotifyVideoTrackEvent(uint32_t track_id,
                                                   EventType event_type,
                                                   void *event_data,
                                                   size_t event_data_size) {
  QMMF_DEBUG("%s Enter ", __func__);
  QMMF_DEBUG("%s Exit ", __func__);
}

void ServiceCallbackHandler::NotifyCameraResult(uint32_t camera_id,
                                                const CameraMetadata &result) {
  assert(client_ != nullptr);
  client_->NotifyCameraResult(camera_id, result);
}

#ifdef HAVE_BINDER
class BpRecorderServiceCallback: public BpInterface<IRecorderServiceCallback> {
 public:
  BpRecorderServiceCallback(const sp<IBinder>& impl)
     : BpInterface<IRecorderServiceCallback>(impl) {}

  ~BpRecorderServiceCallback() {
    track_buffers_map_.clear();
    //TODO: Expose DeleteTrack Api from Binder proxy and call it from service.
  }

  void NotifyRecorderEvent(EventType event, void *payload, size_t size) {

    QMMF_DEBUG("%s Enter ", __func__);
    Parcel data, reply;

    data.writeInterfaceToken(
        IRecorderServiceCallback::getInterfaceDescriptor());
    data.writeUint32(static_cast<underlying_type<EventType>::type>(event));
    data.writeUint32(size);

    android::Parcel::WritableBlob blob;
    if (size) {
      data.writeBlob(size, false, &blob);
      memset(blob.data(), 0x0, size);
      memcpy(blob.data(), payload, size);
    }

    if (REMAP_ALL_BUFFERS == static_cast<uint32_t>(event)) {
      for (auto& iter : track_buffers_map_) {
        uint32_t track_id = iter.first;
        track_buffers_map_.erase(track_id);
      }
    }

    remote()->transact(
        uint32_t(RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_EVENT),
        data, &reply, IBinder::FLAG_ONEWAY);

    if (size) {
      blob.release();
    }
    QMMF_DEBUG("%s Exit ", __func__);
  }

  void NotifySnapshotData(uint32_t camera_id, uint32_t imgcount,
                          BnBuffer& buffer, BufferMeta& meta) {

    Parcel data, reply;
    bool ismapped = false;
    data.writeInterfaceToken(IRecorderServiceCallback::
        getInterfaceDescriptor());
    data.writeUint32(camera_id);
    data.writeUint32(imgcount);

    {
      std::lock_guard<std::mutex> l(snapshot_buffers_lock_);
      ismapped = (snapshot_buffers_.count(buffer.buffer_id) != 0);

      QMMF_VERBOSE("Bp%s: buffer.ion_fd=%d ismapped:%d",
          __func__, buffer.ion_fd, ismapped);
    }
    data.writeInt32(ismapped);

    if (!ismapped) {
      data.writeFileDescriptor(buffer.ion_fd);
      data.writeFileDescriptor(buffer.ion_meta_fd);
      {
        std::lock_guard<std::mutex> l(snapshot_buffers_lock_);
        snapshot_buffers_.emplace(buffer.buffer_id);
      }
      QMMF_VERBOSE("%s: Bp: buffer.ion_fd=%d mapping:%d", __func__,
          buffer.ion_fd, true);
    }
    uint32_t size = sizeof buffer;
    data.writeUint32(size);
    android::Parcel::WritableBlob blob;
    data.writeBlob(size, false, &blob);
    memset(blob.data(), 0x0, size);
    memcpy(blob.data(), reinterpret_cast<void*>(&buffer), size);
    // Pack meta
    size = sizeof (meta);
    data.writeUint32(size);
    android::Parcel::WritableBlob meta_blob;
    data.writeBlob(size, false, &meta_blob);
    memset(meta_blob.data(), 0x0, size);
    memcpy(meta_blob.data(), reinterpret_cast<void*>(&meta), size);

    remote()->transact(uint32_t(RECORDER_SERVICE_CB_CMDS::
        RECORDER_NOTIFY_SNAPSHOT_DATA), data, &reply, IBinder::FLAG_ONEWAY);

    blob.release();
    meta_blob.release();
  }

  void NotifyOfflineProcData(int32_t buf_fd, uint32_t out_size) {

    Parcel data, reply;
    data.writeInterfaceToken(IRecorderServiceCallback::
        getInterfaceDescriptor());
    // This is the client fd and thus passing it as int
    data.writeInt32(buf_fd);
    data.writeUint32(out_size);

    remote()->transact(uint32_t(RECORDER_SERVICE_CB_CMDS::
        RECORDER_NOTIFY_OFFLINE_PROC_DATA), data, &reply, IBinder::FLAG_ONEWAY);
  }

  void NotifyVideoTrackData(uint32_t track_id,
                            std::vector<BnBuffer>& buffers,
                            std::vector<BufferMeta>& metas) {

    QMMF_VERBOSE("Bp%s: Enter", __func__);

    Parcel data, reply;
    data.writeInterfaceToken(IRecorderServiceCallback::
        getInterfaceDescriptor());

    data.writeUint32(track_id);
    data.writeUint32(buffers.size());

    for(uint32_t i = 0; i < buffers.size(); i++) {
      bool ismapped = false;
      {
        std::lock_guard<std::mutex> l(track_buffers_lock_);
        auto& buffer_ids = track_buffers_map_[track_id];

        // If ION fd has already been sent to client, no binder packing is
        // required, only index would be sufficient for client to get mapped
        // buffer from his own map.
        ismapped = (buffer_ids.count(buffers[i].buffer_id) != 0);

        QMMF_VERBOSE("Bp%s: buffers[%d].ion_fd=%d ismapped:%d",
            __func__, i, buffers[i].ion_fd, ismapped);
      }
      // If buffer has not been sent to client then pack the file descriptor
      // and provide hint about incoming fd.
      data.writeInt32(ismapped);

      if (!ismapped) {
        // Pack file descriptor.
        data.writeFileDescriptor(buffers[i].ion_fd);
        bool hasmetafd = (buffers[i].ion_meta_fd > 0);
        data.writeUint32(hasmetafd);
        if (hasmetafd) {
          data.writeFileDescriptor(buffers[i].ion_meta_fd);
        }
        {
          std::lock_guard<std::mutex> l(track_buffers_lock_);
          auto& buffer_ids = track_buffers_map_[track_id];
          buffer_ids.emplace(buffers[i].buffer_id);
        }
        QMMF_VERBOSE("%s: Bp: track_id=%d", __func__, track_id);
        QMMF_VERBOSE("%s: Bp: buffers[%d].ion_fd=%d mapping:%d", __func__,
            i, buffers[i].ion_fd, true);
      }
      uint32_t size = sizeof (BnBuffer);
      data.writeUint32(size);
      android::Parcel::WritableBlob blob;
      data.writeBlob(size, false, &blob);
      memset(blob.data(), 0x0, size);
      memcpy(blob.data(), reinterpret_cast<void*>(&buffers[i]), size);
    }
    // Pack meta
    data.writeUint32(metas.size());
    for(uint32_t i = 0; i < metas.size(); ++i) {
      uint32_t size = sizeof (BufferMeta);
      data.writeUint32(size);
      android::Parcel::WritableBlob meta_blob;
      data.writeBlob(size, false, &meta_blob);
      memset(meta_blob.data(), 0x0, size);
      memcpy(meta_blob.data(), reinterpret_cast<void*>(&metas[i]), size);
    }

    remote()->transact(
        uint32_t(RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_VIDEO_TRACK_DATA),
        data, &reply, IBinder::FLAG_ONEWAY);

    QMMF_VERBOSE("%s: Exit - Sent Message One Way!!", __func__);
  }

  void NotifyVideoTrackEvent(uint32_t track_id,
                             EventType event_type,
                             void *event_data, size_t event_data_size) {

  }

  void NotifyCameraResult(uint32_t camera_id, const CameraMetadata &result) {
    Parcel data, reply;
    data.writeInterfaceToken(IRecorderServiceCallback::getInterfaceDescriptor());
    data.writeUint32(camera_id);
    result.writeToParcel(&data);
    remote()->transact(uint32_t(RECORDER_SERVICE_CB_CMDS::
                                RECORDER_NOTIFY_CAMERA_RESULT), data, &reply,
                                IBinder::FLAG_ONEWAY);
  }

  void NotifyDeleteVideoTrack(uint32_t track_id) {
    QMMF_VERBOSE("Bp%s: Enter", __func__);
    std::lock_guard<std::mutex> l(track_buffers_lock_);
    track_buffers_map_.erase(track_id);
    QMMF_VERBOSE("Bp%s: Exit", __func__);
  }

 private:
  // map <track_id , set <buffer_id> >
  std::map<uint32_t,  std::set<uint32_t> > track_buffers_map_;
  // to protect track_buffers_map_
  std::mutex  track_buffers_lock_;

  // set <buffer_id>
  std::set<uint32_t> snapshot_buffers_;
  // to protect snapshot_buffers_
  std::mutex  snapshot_buffers_lock_;
};

IMPLEMENT_META_INTERFACE(RecorderServiceCallback,
                            "recorder.service.IRecorderServiceCallback");

status_t BnRecorderServiceCallback::onTransact(uint32_t code,
                                               const Parcel& data,
                                               Parcel* reply,
                                               uint32_t flags) {
  QMMF_DEBUG("%s: Enter:(BnRecorderServiceCallback::onTransact)",
      __func__);
  CHECK_INTERFACE(IRecorderServiceCallback, data, reply);

  switch(code) {
    case RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_EVENT: {
      uint32_t event, size;

      data.readUint32(&event);
      data.readUint32(&size);

      android::Parcel::ReadableBlob blob;
      void *payload = nullptr;
      if (size) {
        data.readBlob(size, &blob);
        payload = const_cast<void*>(blob.data());
      }
      NotifyRecorderEvent(static_cast<EventType>(event), payload, size);
      if (size) {
        blob.release();
      }
      return 0;
    }
    break;
    case RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_SNAPSHOT_DATA: {
      uint32_t camera_id, count, size;
      int32_t ismapped = 0;
      int32_t ion_fd = -1, ion_meta_fd = -1;
      data.readUint32(&camera_id);
      data.readUint32(&count);

      data.readInt32(&ismapped);
      if (ismapped == 0) {
        ion_fd = dup(data.readFileDescriptor());
        ion_meta_fd = dup(data.readFileDescriptor());
      }
      data.readUint32(&size);
      android::Parcel::ReadableBlob blob;
      data.readBlob(size, &blob);
      void* buf = const_cast<void*>(blob.data());
      BnBuffer bn_buffer{};
      memcpy(&bn_buffer, buf, size);
      bn_buffer.ion_fd = ion_fd;
      bn_buffer.ion_meta_fd = ion_meta_fd;
      uint32_t meta_size;
      BufferMeta meta{};
      android::Parcel::ReadableBlob meta_blob;
      data.readUint32(&meta_size);
      if (meta_size > 0) {
        data.readBlob(meta_size, &meta_blob);
        void* data = const_cast<void*>(meta_blob.data());
        memcpy(&meta, data, meta_size);
      }
      NotifySnapshotData(camera_id, count, bn_buffer, meta);
      blob.release();
      if (meta_size > 0) {
        meta_blob.release();
      }
      return 0;
    }
    break;
    case RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_OFFLINE_PROC_DATA: {
      uint32_t out_size;
      int32_t buf_fd;
      // This is the client fd
      data.readInt32(&buf_fd);
      data.readUint32(&out_size);
      NotifyOfflineProcData(buf_fd, out_size);
      return NO_ERROR;
    }
    break;
    case RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_VIDEO_TRACK_DATA: {

      uint32_t track_id, vector_size;
      std::vector<BnBuffer> buffers;
      data.readUint32(&track_id);
      data.readUint32(&vector_size);
      QMMF_VERBOSE("Bn%s: vector_size=%d", __func__, vector_size);
      uint32_t size = 0;
      for (uint32_t i = 0; i < vector_size; i++)  {
        int32_t ismapped = 0, hasmetafd = 0;
        int32_t ion_fd = -1, ion_meta_fd = -1;
        data.readInt32(&ismapped);
        if (ismapped == 0) {
          ion_fd = dup(data.readFileDescriptor());
          data.readInt32(&hasmetafd);
          if (hasmetafd == 1) {
            ion_meta_fd = dup(data.readFileDescriptor());
          }
        }
        data.readUint32(&size);
        android::Parcel::ReadableBlob blob;
        data.readBlob(size, &blob);
        void* buffer = const_cast<void*>(blob.data());
        BnBuffer track_buffer;
        memcpy(&track_buffer, buffer, size);
        track_buffer.ion_fd = ion_fd;
        track_buffer.ion_meta_fd = ion_meta_fd;
        buffers.push_back(track_buffer);
        blob.release();
      }
      uint32_t meta_vector_size = 0;
      std::vector<BufferMeta> metas;
      data.readUint32(&meta_vector_size);
      QMMF_VERBOSE("%s: Bn: meta_vector_size=%d", __func__,
          meta_vector_size);
      android::Parcel::ReadableBlob meta_blob;
      for (uint32_t i = 0; i < meta_vector_size; i++)  {
        data.readUint32(&size);
        data.readBlob(size, &meta_blob);
        void* data = const_cast<void*>(meta_blob.data());
        BufferMeta meta;
        memcpy(&meta, data, size);
        metas.push_back(meta);
        meta_blob.release();
      }
      NotifyVideoTrackData(track_id, buffers, metas);
      return 0;
    }
    break;
    case RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_VIDEO_TRACK_EVENT: {
      //TODO:
      return 0;
    }
    break;
    case RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_CAMERA_RESULT: {
      uint32_t camera_id = data.readUint32();
      CameraMetadata meta;
      auto ret = meta.readFromParcel(&data);
      if (NO_ERROR == ret) {
        NotifyCameraResult(camera_id, meta);
      } else {
        QMMF_ERROR("%s Failed to read camera result from parcel: %d\n",
                     __func__, ret);
      }
      return 0;
    }
    break;
    default: {
      QMMF_ERROR("%s Method not supported ", __func__);
    }
    break;
  }
  return 0;
}
#else
RecorderServiceCallbackStub::RecorderServiceCallbackStub() {
  QMMF_INFO("%s: Enter", __func__);
  cb_socket_ = -1;
  client_socket_ = -1;
  socket_recv_buf_ = new char[kMaxSocketBufSize];
  QMMF_INFO("%s: Exit", __func__);
}

RecorderServiceCallbackStub::~RecorderServiceCallbackStub() {
  QMMF_DEBUG("%s: Enter", __func__);

  run_thread_ = false;
  if (callback_thread_.joinable()) {
    callback_thread_.join();
  }

  if (cb_socket_ != -1) {
    close(cb_socket_);
    cb_socket_ = -1;
  }

  if (client_socket_ != -1 ) {
    shutdown(client_socket_, SHUT_RDWR);
    close(client_socket_);
    client_socket_ = -1;
  }

  delete[] socket_recv_buf_;

  QMMF_DEBUG("%s: Exit", __func__);
}

status_t RecorderServiceCallbackStub::Init(uint32_t client_id) {
  QMMF_INFO("%s: Enter", __func__);

  std:;stringstream path;
  path << "/run/cam_server/le_cam_client." << client_id << ".sock";
  socket_path_ = path.str();
  ::unlink(socket_path_.c_str());

  // Create a socket
  cb_socket_ = socket(AF_UNIX, SOCK_STREAM, 0);
  if (cb_socket_ == -1) {
    QMMF_ERROR("%s: sock failure - %s", __func__, strerror(errno));
    return -errno;
  }

  sockaddr_un addr;
  addr.sun_family = AF_UNIX;
  auto size = socket_path_.size();
  snprintf(addr.sun_path, size+1, "%s", socket_path_.c_str());
  addr.sun_path[size+1] = '\0';
  if (bind(cb_socket_, (struct sockaddr *)&addr, sizeof(addr)) == -1) {
    QMMF_ERROR("%s: bind failure - %s", __func__, strerror(errno));
    return -errno;
  }

  // Set permissions for the callback socket
  if (chmod(addr.sun_path, 0666) == -1) {
    QMMF_ERROR("%s: chmod failure - %s", __func__, strerror(errno));
    return -errno;
  }

  // TODO: Check the max queue limit for incoming request
  if (listen(cb_socket_, 5) == -1) {
    QMMF_ERROR("%s: listen failure - %s", __func__, strerror(errno));
    return -errno;
  }

  run_thread_ = true;
  try {
    callback_thread_ = std::thread(&RecorderServiceCallbackStub::ThreadLoop, this);
    QMMF_VERBOSE("%s: Callback thread spawned!", __func__);
  } catch(const std::system_error& e) {
    QMMF_ERROR("%s: error creating callback thread - %s", __func__, e.what());
    return e.code().value();
  }

  QMMF_INFO("%s: Exit: Server is listening on %s", __func__, socket_path_.c_str());
  return 0;
}

void RecorderServiceCallbackStub::ThreadLoop() {
  QMMF_INFO("%s: waiting for connection on %d", __func__, cb_socket_);

  client_socket_ = accept(cb_socket_, nullptr, nullptr);
  if (client_socket_ == -1) {
    QMMF_ERROR("%s: accept failure %s", __func__, strerror(errno));
    close(cb_socket_);
    unlink(socket_path_.c_str());
    return;
  }

  QMMF_INFO("%s: connection accepted new fd %d", __func__, client_socket_);

  std::vector<uint8_t> recv_buffer;

  while (run_thread_) {
    struct msghdr msg = {0};
    struct iovec io;
    char cmsgbuf[CMSG_SPACE(1024)] = {0};
    io.iov_base = socket_recv_buf_;
    io.iov_len = kMaxSocketBufSize;
    msg.msg_iov = &io;
    msg.msg_iovlen = 1;
    msg.msg_control = cmsgbuf;
    msg.msg_controllen = sizeof(cmsgbuf);
    fds_.clear();
    fds_idx_ = 0;
    memset(socket_recv_buf_, 0, kMaxSocketBufSize);

    ssize_t bytes_read = recvmsg(client_socket_, &msg, 0);
    QMMF_VERBOSE("%s: recv %ld bytes", __func__, bytes_read);

    if (bytes_read < 0) {
      QMMF_ERROR("%s: recv failure %s", __func__, strerror(errno));
      break;
    } else if (bytes_read == 0) {
      QMMF_WARN("%s: connection closed", __func__);
      NotifyServerDeath();
      break;
    }

    // Extract file descriptors
    for (struct cmsghdr *cmsg = CMSG_FIRSTHDR(&msg); cmsg != nullptr;
         cmsg = CMSG_NXTHDR(&msg, cmsg)) {
      if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SCM_RIGHTS) {
        int32_t *fds = reinterpret_cast<int32_t *>(CMSG_DATA(cmsg));
        int fd_count = (cmsg->cmsg_len - CMSG_LEN(0)) / sizeof(int32_t);
        for (int i = 0; i < fd_count; ++i) {
          fds_.push_back(fds[i]);
        }
      }
    }

    // Append received data to buffer
    recv_buffer.insert(recv_buffer.end(), socket_recv_buf_, socket_recv_buf_ + bytes_read);

    // Process complete messages
    while (recv_buffer.size() >= 4) {
      uint32_t msg_size = *reinterpret_cast<uint32_t *>(recv_buffer.data());

      QMMF_VERBOSE("%s: msg_size: %d", __func__, msg_size);
      if ((msg_size == 0) || (msg_size > kMaxSocketBufSize)) {
        QMMF_ERROR("%s: Invalid msg_size: %u", __func__, msg_size);
        recv_buffer.clear();
        break;
      }

      if (recv_buffer.size() < msg_size + 4) {
        // Wait for more data
        break;
      }

      RecorderClientCallbacksAsync msg;
      if (!msg.ParseFromArray(recv_buffer.data() + 4, msg_size)) {
        QMMF_ERROR("%s: Failed to parse message", __func__);
        recv_buffer.clear();
        break;
      }

      int ret = ProcessCallbackMsg(msg);
      if (ret != 0) {
        QMMF_ERROR("%s: ProcessCallbackMsg failed", __func__);
        recv_buffer.clear();
        break;
      }

      QMMF_VERBOSE("%s: Processed cmd: %d", __func__, msg.cmd());
      // Remove processed message
      recv_buffer.erase(recv_buffer.begin(), recv_buffer.begin() + msg_size + 4);
    }
  }

  QMMF_INFO("%s: Exit %d", __func__, cb_socket_);
}

status_t RecorderServiceCallbackStub::ProcessCallbackMsg(
    RecorderClientCallbacksAsync &msg) {

  switch(msg.cmd()) {
    case RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_EVENT: {
      NotifyRecorderEventMsg data = msg.recorder_event();
      EventType event = static_cast<EventType>(data.type());
      const void *payload = static_cast<const void*>(data.event_msg().data());
      uint32_t size = data.event_msg().size();
      NotifyRecorderEvent(event, const_cast<void *>(payload), size);
      return 0;
    }
    break;
    case RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_SNAPSHOT_DATA: {
      NotifySnapshotDataMsg data = msg.snapshot_data();
      uint32_t camera_id = data.camera_id();
      uint32_t count = data.img_count();
      BnBuffer bn_buffer;
      bn_buffer.ion_fd = (data.buffer().ion_fd() != -1
          && fds_idx_ < fds_.size()) ? fds_[fds_idx_++] : -1;
      bn_buffer.ion_meta_fd = (data.buffer().ion_meta_fd() != -1
          && fds_idx_ < fds_.size()) ? fds_[fds_idx_++] : -1;
      bn_buffer.img_id = data.buffer().img_id();
      bn_buffer.size = data.buffer().size();
      bn_buffer.timestamp = data.buffer().timestamp();
      bn_buffer.seqnum = data.buffer().seqnum();
      bn_buffer.buffer_id = data.buffer().buffer_id();
      bn_buffer.flags = data.buffer().flags();
      bn_buffer.capacity = data.buffer().capacity();
      QMMF_VERBOSE("%s : INPARAM: buffers: %s", __func__,
          bn_buffer.ToString().c_str());

      BufferMeta meta;
      meta.format = static_cast<BufferFormat>(data.meta().format());
      meta.n_planes = data.meta().n_planes();
      for (auto i = 0; i < meta.n_planes; i++) {
        auto p_info = data.meta().info(i);
        meta.planes[i].stride = p_info.stride();
        meta.planes[i].scanline = p_info.scanline();
        meta.planes[i].width = p_info.width();
        meta.planes[i].height = p_info.height();
        meta.planes[i].offset = p_info.offset();
        meta.planes[i].size = p_info.size();
      }

      NotifySnapshotData(camera_id, count, bn_buffer, meta);
      return 0;
    }
    break;
    case RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_VIDEO_TRACK_DATA: {
      NotifyVideoTrackDataMsg data = msg.video_track_data();
      uint32_t track_id = data.track_id();
      std::vector<BnBuffer> buffers;
      for (auto &&b_data : data.buffers()) {
        BnBuffer buffer;
        buffer.ion_fd = (b_data.ion_fd() != -1 && fds_idx_ < fds_.size())
            ? fds_[fds_idx_++] : -1;
        buffer.ion_meta_fd = (b_data.ion_meta_fd() != -1 &&
            fds_idx_ < fds_.size()) ? fds_[fds_idx_++] : -1;
        buffer.img_id = b_data.img_id();
        buffer.size = b_data.size();
        buffer.timestamp = b_data.timestamp();
        buffer.seqnum = b_data.seqnum();
        buffer.buffer_id = b_data.buffer_id();
        buffer.flags = b_data.flags();
        buffer.capacity = b_data.capacity();
        QMMF_VERBOSE("%s : INPARAM: buffers: %s", __func__,
            buffer.ToString().c_str());
        buffers.push_back(buffer);
      }

      std::vector<BufferMeta> metas;
      for (auto &&m_data : data.metas()) {
        BufferMeta meta = {};
        meta.format = static_cast<BufferFormat>(m_data.format());
        meta.n_planes = m_data.n_planes();
        for (auto i = 0; i < meta.n_planes; i++) {
          auto p_info = m_data.info(i);
          meta.planes[i].stride = p_info.stride();
          meta.planes[i].scanline = p_info.scanline();
          meta.planes[i].width = p_info.width();
          meta.planes[i].height = p_info.height();
          meta.planes[i].offset = p_info.offset();
          meta.planes[i].size = p_info.size();
        }
        metas.push_back(meta);
      }
      NotifyVideoTrackData(track_id, buffers, metas);
      return 0;
    }
    break;
    case RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_VIDEO_TRACK_EVENT: {
      return 0;
    }
    case RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_OFFLINE_CAMERA_DATA: {
      NotifyOfflineCameraDataMsg data = msg.offline_camera_data();

      int32_t buf_fd = data.buf_fd();
      uint32_t out_size = data.encoded_size();

      NotifyOfflineProcData(buf_fd, out_size);
      return 0;
    }
    break;
    case RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_CAMERA_RESULT: {
      NotifyCameraResultMsg data = msg.camera_result();
      uint32_t cam_id = data.camera_id();
      CameraMetadata meta;
      const std::string &result_data = data.result_meta();

      if (result_data.empty()) {
        return 0;
      }

      uint8_t *raw_buf = new uint8_t[result_data.size()];
      camera_metadata_t *meta_buffer =
          ::qmmf::CameraMetadata::copy_camera_metadata(
              raw_buf, result_data.size(),
              reinterpret_cast<const camera_metadata_t *>(result_data.data()));

      if (meta_buffer == nullptr) {
        delete[] raw_buf;
        return 0;
      }

      meta.clear();
      meta.acquire(meta_buffer);
      NotifyCameraResult(cam_id, meta);
      return 0;
    }
    break;
    default: {
      QMMF_ERROR("%s Method not supported ", __func__);
    }
    break;
  }

  return -1;
}

void RecorderServiceCallbackStub::NotifyServerDeath() {
  QMMF_INFO("%s Enter", __func__);
  QMMF_INFO("%s Exit", __func__);
}

#endif // HAVE_BINDER
}; //namespace qmmf

}; //namespace recorder
