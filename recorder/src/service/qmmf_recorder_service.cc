/*
 * Copyright (c) 2016-2021, The Linux Foundation. All rights reserved.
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

#define LOG_TAG "RecorderService"

#ifndef HAVE_BINDER
#include <cmath>
#include <systemd/sd-daemon.h>
#endif
#include "common/config/qmmf_config.h"
#include "recorder/src/service/qmmf_recorder_service.h"

namespace qmmf {

namespace recorder {

#ifndef HAVE_BINDER
extern "C" {

int CreateRecorderServiceInstance(void) {
  QMMF_INFO("%s: Starting RecorderService main loop", __func__);

  qmmf::recorder::RecorderService server;
  // The constructor completes socket setup and recorder initialization.
  int ret = sd_notify(0, "READY=1");
  if (ret < 0) {
    QMMF_ERROR("%s: Failed to notify systemd: %s", __func__, strerror(-ret));
    return ret;
  }
  server.MainLoop();

  QMMF_INFO("%s: RecorderService main loop exited", __func__);
  return 0;
}
}
#endif

#ifndef HAVE_BINDER
ThreadPool::ThreadPool()
    : stop_(false), total_tasks_executed_(0), total_tasks_cancelled_(0) {
  size_t num_threads = std::thread::hardware_concurrency();
  num_threads = num_threads > 0 ? num_threads : 1;
  for (size_t i = 0; i < num_threads; ++i) {
    QMMF_INFO("%s: Pool start thread %lu", __func__, i);

    worker_states_.emplace_back(
        false); // Initialize per-thread state to not canceled.
    workers_.emplace_back([this, i] {
      while (true) {
        std::function<void()> task;
        {
          std::unique_lock<std::mutex> lock(queue_mutex_);
          QMMF_VERBOSE("%s: waiting for work on thread:%lu", __func__, i);
          condition_.wait(lock, [this] { return stop_ || HasTasks(); });
          if (stop_ && !HasTasks()) {
            return;
          }
          QMMF_VERBOSE("%s: got work on thread:%lu", __func__, i);

          // Get the highest-priority task from the queue.
          task = std::move(GetHighestPriorityTask());
        }
        try {
          // Check for cancellation before executing the task.
          if (!IsTaskCancelled(i)) {
            task();
            std::unique_lock<std::mutex> lock(executed_mutex_);
            ++total_tasks_executed_;
          }
        } catch (const std::exception &e) {
          QMMF_ERROR("%s: Thread pool caught an exception: %s", __func__, e.what());
        }
      }
    });
  }
}

template <typename Func>
auto ThreadPool::Enqueue(Func &&func, TASK_PRIORITY priority)
    -> std::future<decltype(func())> {
  using ReturnType = decltype(func());
  auto task = std::make_shared<std::packaged_task<ReturnType()>>(
      std::forward<Func>(func));
  auto result = task->get_future();
  {
    std::unique_lock<std::mutex> lock(queue_mutex_);
    if (stop_) {
      throw std::runtime_error("enqueue on stopped ThreadPool");
    }
    TaskPriorityWrapper TaskWrapper(priority, [task]() { (*task)(); });
    tasks_.push(std::move(TaskWrapper));
  }

  QMMF_VERBOSE("%s: notifying task ", __func__);
  condition_.notify_one();
  return result;
}

void ThreadPool::CancelAllTasks() {
  {
    std::unique_lock<std::mutex> lock(queue_mutex_);
    while (!tasks_.empty()) {
      tasks_.pop();
      ++total_tasks_cancelled_;
    }
  }
  condition_.notify_all();
}

// Set the cancellation flag for the specified thread.
void ThreadPool::SetTaskCancelled(size_t thread_id) {
  std::lock_guard<std::mutex> lock(thread_state_mutex_);
  if (thread_id < worker_states_.size()) {
    worker_states_[thread_id] = true;
  }
}

// Check if the task for the specified thread is canceled.
bool ThreadPool::IsTaskCancelled(size_t thread_id) const {
  std::lock_guard<std::mutex> lock(thread_state_mutex_);
  if (thread_id < worker_states_.size()) {
    return worker_states_[thread_id];
  }
  return false;
}
#endif // !HAVE_BINDER

RecorderService::RecorderService() {

  QMMF_GET_LOG_LEVEL();
  QMMF_KPI_GET_MASK();

#ifndef HAVE_BINDER
  run_ = false;
  socket_recv_buf_ = nullptr;
  socket_ = -1;

  if (SetupSocket() != 0) {
    QMMF_ERROR("%s: Socket Setup failed!", __func__);
    throw errno;
  }

  // Otherwise, initialize the recorder on the first client connection.
  int32_t n_preload = Property::Get("persist.qmmf.preload.cameras", 0);
  if (n_preload == 0) {
    QMMF_INFO("%s: RecorderService Instantiated! ", __func__);
    QMMF_KPI_DETAIL();
    return;
  }
#endif // !HAVE_BINDER

#ifdef HAVE_BINDER
  int32_t n_preload = Property::Get("persist.qmmf.preload.cameras", 0);
  if (n_preload != 0) {
#endif
  // Preload the recorder at bootup.
  recorder_.reset(RecorderImpl::CreateRecorder());
  if (!recorder_) {
    QMMF_ERROR("%s: Can't create Recorder Instance!!", __func__);
  } else {
#ifdef HAVE_BINDER
    std::function< const sp<RemoteCallBack>& (uint32_t id)>
      remote_cb_handle = [&] (uint32_t id) -> const sp<RemoteCallBack>& {
        QMMF_VERBOSE("%s: Client(%u): RemoteCallback request!", __func__, id);
        assert(remote_cb_list_.count(id) != 0);
        return remote_cb_list_[id];
    };
#else
    std::function< const std::shared_ptr<RemoteCallBack>& (uint32_t id)>
      remote_cb_handle = [&] (uint32_t id) ->  std::shared_ptr<RemoteCallBack>& {
        QMMF_VERBOSE("%s: Client(%u): RemoteCallback request!",
                      __func__, id);
        assert(remote_cb_list_.count(id) != 0);
        return remote_cb_list_[id];
    };
#endif // HAVE_BINDER
    auto ret = recorder_->Init(remote_cb_handle);
    if (ret != 0) {
      QMMF_ERROR("%s: Recorder Initialization failed!", __func__);
      recorder_.reset();
      throw ret;
    }
  }
#ifdef HAVE_BINDER
  }
#endif

  QMMF_INFO("%s: RecorderService Instantiated! ", __func__);
  QMMF_KPI_DETAIL();
}

RecorderService::~RecorderService() {

  QMMF_INFO("%s: Enter ", __func__);
#ifndef HAVE_BINDER
  close(socket_);
  unlink(socket_path_.c_str());

  run_ = false;
  // Clean up all client sockets
  for (const auto& [socket, id]: client_sockets_) {
    close(socket);
  }
  client_sockets_.clear();
  delete[] socket_recv_buf_;
#endif // !HAVE_BINDER
  QMMF_INFO("%s: Exit ", __func__);
  QMMF_KPI_DETAIL();
}

#ifdef HAVE_BINDER
status_t RecorderService::onTransact(uint32_t code, const Parcel& data,
                                     Parcel* reply, uint32_t flag) {

  QMMF_DEBUG("%s: Enter:(RecorderServiceStub::onTransact)", __func__);
  CHECK_INTERFACE(IRecorderService, data, reply);
  int32_t ret = 0;

  switch (code) {
    case RECORDER_CONNECT: {
      sp<IRecorderServiceCallback> client_cb_handle = interface_cast
          <IRecorderServiceCallback>(data.readStrongBinder());
      uint32_t client_id;
      ret = Connect(client_cb_handle, &client_id);
      reply->writeUint32(client_id);
      reply->writeInt32(ret);
      return 0;
    }
    break;
      case RECORDER_DISCONNECT: {
        uint32_t client_id;
        data.readUint32(&client_id);
        ret = Disconnect(client_id);
        reply->writeInt32(ret);
        return 0;
      }
      break;
      case RECORDER_START_CAMERA: {
        uint32_t camera_id, enable_flag;
        bool enable_result_cb;
        uint32_t client_id;
        float framerate;
        data.readUint32(&client_id);
        data.readUint32(&camera_id);
        data.readFloat(&framerate);
        data.readUint32(&enable_flag);
        enable_result_cb = (1 == enable_flag) ? true : false;
        uint32_t extra_blob_size;
        android::Parcel::ReadableBlob extra_blob;
        data.readUint32(&extra_blob_size);
        data.readBlob(extra_blob_size, &extra_blob);
        CameraExtraParam extra_param(extra_blob.data(), extra_blob_size);
        ret = StartCamera(client_id, camera_id, framerate,
                          extra_param, enable_result_cb);
        extra_blob.release();
        reply->writeInt32(ret);
        return 0;
      }
      break;
      case RECORDER_STOP_CAMERA: {
        uint32_t client_id, camera_id;
        data.readUint32(&client_id);
        data.readUint32(&camera_id);
        ret = StopCamera(client_id, camera_id);
        reply->writeInt32(ret);
        return 0;
      }
      break;
      case RECORDER_CREATE_VIDEOTRACK: {
        uint32_t client_id, track_id;
        uint32_t blob_size, extra_blob_size;
        data.readUint32(&client_id);
        data.readUint32(&track_id);
        android::Parcel::ReadableBlob blob;
        data.readUint32(&blob_size);
        data.readBlob(blob_size, &blob);
        android::Parcel::ReadableBlob extra_blob;
        data.readUint32(&extra_blob_size);
        data.readBlob(extra_blob_size, &extra_blob);
        VideoTrackParam video_track_param;
        assert(blob_size == sizeof(video_track_param));
        memcpy(&video_track_param, blob.data(), blob_size);

        VideoExtraParam xtraparam(extra_blob.data(), extra_blob_size);
        ret = CreateVideoTrack(client_id, track_id,
                               video_track_param, xtraparam);
        blob.release();
        extra_blob.release();
        reply->writeInt32(ret);
        return 0;
      }
      break;
      case RECORDER_DELETE_VIDEOTRACK: {
        uint32_t client_id, track_id;
        data.readUint32(&client_id);
        data.readUint32(&track_id);
        ret = DeleteVideoTrack(client_id, track_id);
        reply->writeInt32(ret);
        return 0;
      }
      break;
      case RECORDER_START_VIDEOTRACKS: {
        uint32_t client_id, n_tracks, id;
        std::unordered_set<uint32_t> track_ids;
        data.readUint32(&client_id);
        data.readUint32(&n_tracks);
        for (uint32_t idx = 0; idx < n_tracks; idx++)  {
          data.readUint32(&id);
          track_ids.emplace(id);
        }
        ret = StartVideoTracks(client_id, track_ids);
        reply->writeInt32(ret);
        return 0;
      }
      break;
      case RECORDER_STOP_VIDEOTRACKS: {
        uint32_t client_id, n_tracks, id;
        std::unordered_set<uint32_t> track_ids;
        data.readUint32(&client_id);
        data.readUint32(&n_tracks);
        for (uint32_t idx = 0; idx < n_tracks; idx++)  {
          data.readUint32(&id);
          track_ids.emplace(id);
        }
        ret = StopVideoTracks(client_id, track_ids);
        reply->writeInt32(ret);
        return 0;
      }
      break;
      case RECORDER_RETURN_TRACKBUFFER: {
        uint32_t client_id, track_id;
        data.readUint32(&client_id);
        data.readUint32(&track_id);

        std::vector<BnBuffer> buffers;
        if (track_id < 100) {
          uint32_t vector_size;
          data.readUint32(&vector_size);
          for (uint32_t i = 0; i < vector_size; i++)  {
            uint32_t size;
            data.readUint32(&size);
            android::Parcel::ReadableBlob blob;
            data.readBlob(size, &blob);
            void* buffer = const_cast<void*>(blob.data());
            BnBuffer track_buffer;
            assert(size == sizeof(track_buffer));
            memcpy(&track_buffer, buffer, size);
            buffers.push_back(track_buffer);
            blob.release();
          }
        } else {
          size_t num_buffers = data.readInt32();
          for (size_t index = 0; index < num_buffers; ++index) {
            BnBuffer buffer;
            buffer.FromParcel(data, false);
            buffers.push_back(buffer);
          }
        }
        ret = ReturnTrackBuffer(client_id, track_id, buffers);
        reply->writeInt32(ret);
        return 0;
      }
      break;
      case RECORDER_SET_VIDEOTRACK_PARAMS: {
        uint32_t client_id, track_id;
        uint32_t param_type, blob_size;
        data.readUint32(&client_id);
        data.readUint32(&track_id);
        data.readUint32(&param_type);
        data.readUint32(&blob_size);
        android::Parcel::ReadableBlob blob;
        data.readBlob(blob_size, &blob);
        void* param = const_cast<void*>(blob.data());
        ret = SetVideoTrackParam(client_id, track_id,
                                 static_cast<VideoParam>(param_type),
                                 param, blob_size);
        reply->writeInt32(ret);
        blob.release();
        return 0;
      }
      break;
      case RECORDER_DYNAMIC_CAPTURE_IMAGE: {
        uint32_t client_id, camera_id, type, n_burst, meta_size, pad_group_size,
            pad;
        std::vector<std::vector<uint32_t>> pad_group;
        data.readUint32(&client_id);
        data.readUint32(&camera_id);
        data.readUint32(&pad_group_size);

        pad_group.resize(pad_group_size);
        for (int32_t i = 0; i < pad_group_size; i++) {
          uint32_t pad_size;
          data.readUint32(&pad_size);
          for (int32_t j = 0; j < pad_size; j++) {
            data.readUint32(&pad);
            pad_group[i].push_back(pad);
          }
        }

        for (auto &group : pad_group) {
          for (auto &pad : group) {
            QMMF_ERROR("%s pad = %d", __func__, pad);
          }
        }

        data.readUint32(&type);
        data.readUint32(&n_burst);
        data.readUint32(&meta_size);
        std::vector<CameraMetadata> meta_array;
        for (uint32_t i = 0; i < meta_size; ++i) {
          CameraMetadata meta;
          camera_metadata_t *m = nullptr;
          ret = meta.readFromParcel(data, &m);
          if ((NO_ERROR != ret) || (nullptr == m)) {
            QMMF_ERROR("%s: Metadata parcel read failed: %d meta(%p)", __func__,
                       ret, m);
            reply->writeInt32(ret);
            return ret;
          }
          meta.clear();
          meta.append(m);
          meta_array.push_back(meta);
          // We need to release this memory as meta.append() makes copy of this
          // memory
          free(m);
        }
        ret = CaptureImage(client_id, camera_id, pad_group,
                                  static_cast<SnapshotType>(type), n_burst,
                                  meta_array);

        // Clear the metadata buffers and free all storage used by it
        for (auto& meta : meta_array) {
          meta.clear();
        }

        reply->writeInt32(ret);
        return NO_ERROR;

      } break;
      case RECORDER_CAPTURE_IMAGE: {
        uint32_t client_id, camera_id, type, n_images, meta_size;
        data.readUint32(&client_id);
        data.readUint32(&camera_id);
        data.readUint32(&type);
        data.readUint32(&n_images);
        data.readUint32(&meta_size);
        std::vector<CameraMetadata> meta_array;
        for (uint32_t i = 0; i < meta_size; ++i) {
          CameraMetadata meta;
          camera_metadata_t *m = nullptr;
          ret = meta.readFromParcel(data, &m);
          if ((0 != ret) || (nullptr == m)) {
            QMMF_ERROR("%s: Metadata parcel read failed: %d meta(%p)",
                __func__, ret, m);
            reply->writeInt32(ret);
            return ret;
          }
          meta.clear();
          meta.append(m);
          meta_array.push_back(meta);
          //We need to release this memory as meta.append() makes copy of this memory
          free(m);
        }
        ret = CaptureImage(client_id, camera_id,
                           static_cast<SnapshotType>(type), n_images,
                           meta_array);

        // Clear the metadata buffers and free all storage used by it
        for (auto meta:meta_array) {
          meta.clear();
        }

        reply->writeInt32(ret);
        return 0;
      }
      break;
      case RECORDER_CONFIG_IMAGECAPTURE: {
        uint32_t client_id, camera_id, image_id, img_param_blob_size, blob_size;
        data.readUint32(&client_id);
        data.readUint32(&camera_id);
        data.readUint32(&image_id);
        data.readUint32(&img_param_blob_size);
        android::Parcel::ReadableBlob img_param_blob;
        data.readBlob(img_param_blob_size, &img_param_blob);
        ImageParam param;
        assert(img_param_blob_size == sizeof(param));
        memcpy(&param, img_param_blob.data(), img_param_blob_size);
        data.readUint32(&blob_size);
        android::Parcel::ReadableBlob blob;
        data.readBlob(blob_size, &blob);
        ImageExtraParam xtraparam(blob.data(), blob_size);
        ret = ConfigImageCapture(client_id, camera_id, image_id, param, xtraparam);
        reply->writeInt32(ret);
        blob.release();
        img_param_blob.release();
        return 0;
      }
      break;
      case RECORDER_CANCEL_IMAGECAPTURE: {
        uint32_t client_id, camera_id, image_id, cache;
        data.readUint32(&client_id);
        data.readUint32(&camera_id);
        data.readUint32(&image_id);
        data.readUint32(&cache);
        ret = CancelCaptureImage(client_id, camera_id, image_id, cache);
        reply->writeInt32(ret);
        return 0;
      }
      break;
      case  RECORDER_RETURN_IMAGECAPTURE_BUFFER: {
        uint32_t client_id, camera_id, buffer_id;
        data.readUint32(&client_id);
        data.readUint32(&camera_id);
        data.readUint32(&buffer_id);
        ret = ReturnImageCaptureBuffer(client_id, camera_id, buffer_id);
        reply->writeInt32(ret);
        return 0;
      }
      break;
      case RECORDER_SET_CAMERA_PARAMS: {
        uint32_t client_id, camera_id;
        data.readUint32(&client_id);
        data.readUint32(&camera_id);
        CameraMetadata meta;
        camera_metadata_t *m = nullptr;
        ret = meta.readFromParcel(data, &m);
        if ((0 != ret) || (nullptr == m)) {
          QMMF_ERROR("%s: Metadata parcel read failed: %d meta: %p\n",
              __func__, ret, m);
          reply->writeInt32(ret);
          return ret;
        }
        meta.clear();
        meta.append(m);
        ret = SetCameraParam(client_id, camera_id, meta);

        // Clear the metadata buffer and free all storage used by it
        meta.clear();
        //We need to release this memory as meta.append() makes copy of this memory
        free(m);
        reply->writeInt32(ret);
        return 0;
      }
      break;
      case RECORDER_GET_CAMERA_PARAMS: {
        uint32_t client_id, camera_id;
        data.readUint32(&client_id);
        data.readUint32(&camera_id);
        CameraMetadata meta;
        ret = GetCameraParam(client_id, camera_id, meta);
        reply->writeInt32(ret);
        if (0 == ret) {
          ret = meta.writeToParcel(reply);
          if (0 != ret) {
            QMMF_ERROR("%s: Metadata parcel write failed: %d\n",
                       __func__, ret);
          }
        }
        meta.clear();
        return 0;
      }
      break;
      case RECORDER_SET_CAMERA_SESSION_PARAMS: {
        uint32_t client_id, camera_id;
        data.readUint32(&client_id);
        data.readUint32(&camera_id);
        CameraMetadata meta;
        camera_metadata_t *m = nullptr;
        ret = meta.readFromParcel(data, &m);
        if ((NO_ERROR != ret) || (nullptr == m)) {
          QMMF_ERROR("%s: Metadata parcel read failed: %d meta: %p\n",
              __func__, ret, m);
          reply->writeInt32(ret);
          return ret;
        }
        meta.clear();
        meta.append(m);
        ret = SetCameraSessionParam(client_id, camera_id, meta);

        // Clear the metadata buffer and free all storage used by it
        meta.clear();
        //We need to release this memory as meta.append() makes copy of this memory
        free(m);
        reply->writeInt32(ret);
        return NO_ERROR;
      }
      break;
      case RECORDER_SET_SHDR: {
        uint32_t client_id, camera_id;
        int32_t enable;
        data.readUint32(&client_id);
        data.readUint32(&camera_id);
        data.readInt32(&enable);
        ret = SetSHDR(client_id, camera_id, enable);
        reply->writeInt32(ret);
        return 0;
      }
      break;
      case RECORDER_GET_DEFAULT_CAPTURE_PARAMS: {
        uint32_t client_id, camera_id;
        data.readUint32(&client_id);
        data.readUint32(&camera_id);
        CameraMetadata meta;
        ret = GetDefaultCaptureParam(client_id, camera_id, meta);
        reply->writeInt32(ret);
        if (0 == ret) {
          ret = meta.writeToParcel(reply);
          if (0 != ret) {
            QMMF_ERROR("%s: Metadata parcel write failed: %d\n",
                       __func__, ret);
          }
        }
        meta.clear();
        return 0;
      }
      break;
      case RECORDER_GET_CAMERA_CHARACTERISTICS: {
        uint32_t client_id, camera_id;
        data.readUint32(&client_id);
        data.readUint32(&camera_id);
        CameraMetadata meta;
        ret = GetCameraCharacteristics(client_id, camera_id, meta);
        reply->writeInt32(ret);
        if (0 == ret) {
          ret = meta.writeToParcel(reply);
          if (0 != ret) {
            QMMF_ERROR("%s: Metadata parcel write failed: %d\n",
                       __func__, ret);
          }
        }
        meta.clear();
        return 0;
      }
      break;
      case RECORDER_GET_STATIC_CAMERA_INFO: {
        uint32_t client_id;
        data.readUint32(&client_id);
        std::vector<CameraMetadata> meta;
        ret = GetCamStaticInfo(client_id, meta);
        reply->writeInt32(ret);
        reply->writeUint32(meta.size());
        for (uint8_t i = 0; i < meta.size(); ++i) {
          meta[i].writeToParcel(reply);
        }
        return 0;
      }
      break;
      case RECORDER_GET_FEATURE_CAPABILITIES: {
        uint32_t client_id;
        data.readUint32(&client_id);
        FeatureCapabilityMap capabilities;
        ret = GetFeatureCapabilities(client_id, capabilities);

        if (NO_ERROR == ret) {
          for (const auto& cap_item : capabilities) {
            if ((cap_item.second.type != TYPE_BOOL) &&
                (cap_item.second.type != TYPE_INT32) &&
                (cap_item.second.type != TYPE_FLOAT)) {
              QMMF_ERROR("%s: Unsupported capability type(%d) for key(%d)",
                         __func__, cap_item.second.type, cap_item.first);
              ret = BAD_VALUE;
              break;
            }
          }
        }

        reply->writeInt32(ret);
        if (NO_ERROR == ret) {
          reply->writeUint32(capabilities.size());
          for (const auto& cap_item : capabilities) {
            reply->writeInt32(static_cast<int32_t>(cap_item.first));
            reply->writeInt32(static_cast<int32_t>(cap_item.second.type));
            switch (cap_item.second.type) {
              case TYPE_BOOL:
                reply->writeInt32(cap_item.second.bool_value ? 1 : 0);
                break;
              case TYPE_INT32:
                reply->writeInt32(cap_item.second.int_value);
                break;
              case TYPE_FLOAT:
                reply->writeFloat(cap_item.second.float_value);
                break;
              default:
                // Guarded by validation above.
                break;
            }
          }
        }
        return NO_ERROR;
      }
      break;
      case RECORDER_GET_VENDOR_TAG_DESCRIPTOR: {
        std::shared_ptr<VendorTagDescriptor> desc;
        ret = GetVendorTagDescriptor(desc);
        reply->writeInt32(ret);
        if (0 == ret) {
          ret = desc->writeToParcel(reply);
          if (0 != ret) {
            QMMF_ERROR("%s: VendorTagDescriptor parcel write failed: %d\n",
                       __func__, ret);
          }
        }
#ifdef HAVE_BINDER
        desc.reset();
#else
        desc.clear();
#endif // HAVE_BINDER
        return 0;
      }
      break;
      case RECORDER_GET_OFFLINE_PARAMS: {
        uint32_t client_id, in_params_blob_size;
        data.readUint32(&client_id);
        data.readUint32(&in_params_blob_size);
        android::Parcel::ReadableBlob in_params_blob;
        data.readBlob(in_params_blob_size, &in_params_blob);
        OfflineCameraInputParams in_params;
        assert(in_params_blob_size == sizeof(in_params));
        memcpy(&in_params, in_params_blob.data(), in_params_blob_size);

        OfflineCameraOutputParams out_params;
        ret = GetOfflineParams(client_id, in_params, out_params);
        reply->writeInt32(ret);
        if (NO_ERROR == ret) {
          uint32_t out_params_blob_size = sizeof(out_params);
          reply->writeUint32(out_params_blob_size);
          android::Parcel::WritableBlob blob;
          reply->writeBlob(out_params_blob_size, false, &blob);
          memcpy(blob.data(), &out_params, out_params_blob_size);
        }
        return 0;
      }
      break;
      case RECORDER_CONFIGURE_OFFLINE_PROC: {
        uint32_t client_id, proc_params_blob_size;
        data.readUint32(&client_id);
        data.readUint32(&proc_params_blob_size);
        android::Parcel::ReadableBlob proc_params_blob;
        data.readBlob(proc_params_blob_size, &proc_params_blob);
        OfflineCameraCreateParams params;
        assert(proc_params_blob_size == sizeof(params) -
            sizeof(CameraMetadata) * 2);
        memcpy(&params, proc_params_blob.data(), proc_params_blob_size);

        camera_metadata_t *m0 = nullptr;
        camera_metadata_t *m1 = nullptr;
        ret = params.session_meta[0].readFromParcel(data, &m0);
        if (0 != ret) {
          QMMF_ERROR("%s: Metadata parcel read failed: %d meta: %p\n",
              __func__, ret, m0);
          reply->writeInt32(ret);
          return ret;
        }
        ret = params.session_meta[1].readFromParcel(data, &m1);
        if (0 != ret) {
          QMMF_ERROR("%s: Metadata parcel read failed: %d meta: %p\n",
              __func__, ret, m1);
          reply->writeInt32(ret);
          return ret;
        }
        params.session_meta[0].clear();
        params.session_meta[1].clear();
        if (m0) {
          params.session_meta[0].append(m0);
        }
        if (m1) {
          params.session_meta[1].append(m1);
        }
        ret = CreateOfflineProcess(client_id, params);

        // Clear the metadata buffer and free all storage used by it
        params.session_meta[0].clear();
        params.session_meta[1].clear();
        //We need to release this memory as meta.append() makes copy of this memory
        if (m0) {
          free(m0);
        }
        if (m1) {
          free(m1);
        }
        reply->writeInt32(ret);
        return 0;
      }
      break;
      case RECORDER_ENCODE_OFFLINE_PROC: {
        uint32_t client_id;
        data.readUint32(&client_id);

        uint32_t present;
        BnBuffer in_buf0 = {};
        BnBuffer in_buf1 = {};
        BnBuffer out_buf = {};
        in_buf0.ion_fd = in_buf1.ion_fd = out_buf.ion_fd = -1;
        // Input buffer
        data.readUint32(&present);
        if (!present) {
          in_buf0.ion_fd = dup(data.readFileDescriptor());
        }
        data.readUint32(&in_buf0.buffer_id);
        data.readUint32(&present);
        if (!present) {
          in_buf1.ion_fd = dup(data.readFileDescriptor());
        }
        data.readUint32(&in_buf1.buffer_id);

        // Output buffer
        data.readUint32(&present);
        if (!present) {
          out_buf.ion_fd = dup(data.readFileDescriptor());
        }
        data.readUint32(&out_buf.buffer_id);

        CameraMetadata meta;
        camera_metadata_t *m = nullptr;
        ret = meta.readFromParcel(data, &m);
        if (0 != ret) {
          QMMF_ERROR("%s: Metadata parcel read failed: %d meta: %p\n",
              __func__, ret, m);
          reply->writeInt32(ret);
          return ret;
        }
        meta.clear();
        if (m) {
          meta.append(m);
        }

        ret = ProcOfflineProcess(client_id, in_buf0, in_buf1, out_buf, meta);

        // Clear the metadata buffer and free all storage used by it
        meta.clear();
        //We need to release this memory as meta.append() makes copy of this memory
        if (m) {
          free(m);
        }

        reply->writeInt32(ret);

        return 0;
      }
      break;
      case RECORDER_DESTROY_OFFLINE_PROC: {
        uint32_t client_id;
        data.readUint32(&client_id);
        ret = DestroyOfflineProcess(client_id);
        reply->writeInt32(ret);

        return 0;
      }
      break;
      default: {
        QMMF_ERROR("RecorderService:%s:Method is not supported !",__func__);
        reply->writeInt32(-1);
      }
      break;
  }
  return 0;
}

status_t RecorderService::Connect(const sp<IRecorderServiceCallback>&
                                  service_cb, uint32_t* client_id) {

  QMMF_DEBUG("%s: Enter ", __func__);
  QMMF_KPI_DETAIL();
  status_t ret;

  std::lock_guard<std::mutex> lock(lock_);

  if (!recorder_) {
    recorder_.reset(RecorderImpl::CreateRecorder());
    if (!recorder_) {
      QMMF_ERROR("%s: Can't create Recorder Instance!!", __func__);
      return -ENOMEM;
    }
    std::function< const sp<RemoteCallBack>& (uint32_t id)>
      remote_cb_handle = [&] (uint32_t id) -> sp<RemoteCallBack>& {
        QMMF_VERBOSE("%s: Client(%u): RemoteCallback request!",
                      __func__, id);
        assert(remote_cb_list_.count(id) != 0);
        return remote_cb_list_[id];
    };
    ret = recorder_->Init(remote_cb_handle);
    if (ret != 0) {
      QMMF_ERROR("%s: Recorder initialization failed!", __func__);
      recorder_.reset();
      return ret;
    }
  }

  ret = GetUniqueClientID(client_id);
  if (ret != 0) {
    QMMF_ERROR("%s: Too many active clients (255)!", __func__);
    return ret;
  }

  sp<RemoteCallBack> remote_callback;
  remote_callback = new RemoteCallBack(*client_id, service_cb);
  if (!remote_callback.get()) {
      QMMF_ERROR("%s: Unable to allocate remote callback!", __func__);
      return -ENODEV;
  }

  sp<DeathNotifier> death_notifier = new DeathNotifier();
  if (!death_notifier.get()) {
    QMMF_ERROR("%s: Unable to allocate death notifier!", __func__);
    return -ENODEV;
  }
  NotifyClientDeath notify_death = [this, capture_client_id = *client_id] {
      ClientDeathHandler(capture_client_id);
  };
  death_notifier->SetDeathNotifyCB(notify_death);

  // Link death notifier to remote handle.
  IInterface::asBinder(remote_callback->getRemoteClient())
      ->linkToDeath(death_notifier);

  remote_cb_list_.emplace(*client_id, remote_callback);
  death_notifier_list_.emplace(*client_id, death_notifier);

  recorder_->RegisterClient(*client_id);

  QMMF_INFO("%s: Service is connected with client (%d)", __func__, *client_id);

  QMMF_DEBUG("%s: Exit client_id(%d)", __func__, *client_id);
  return 0;
}
#else
status_t RecorderService::SetupSocket() {
  socket_path_ = "/run/cam_server/le_cam_socket";

  if (unlink(socket_path_.c_str()) == -1) {
    QMMF_WARN("%s: unlink failure for path(%s) %s, errno: %d", __func__,
               socket_path_.c_str(), strerror(errno), errno);
  }

  // Create a socket
  socket_ = socket(AF_UNIX, SOCK_STREAM, 0);
  if (socket_ == -1) {
    QMMF_ERROR("%s: socket failure %s", __func__, strerror(errno));
    return -errno;
  }

  sockaddr_un addr;
  addr.sun_family = AF_UNIX;
  auto size = socket_path_.size();
  snprintf(addr.sun_path, size+1, "%s", socket_path_.c_str());
  addr.sun_path[size+1] = '\0';

  // Bind the socket to the address
  if (bind(socket_, (struct sockaddr *)&addr, sizeof(addr)) == -1) {
    QMMF_ERROR("%s: bind failure %s", __func__, strerror(errno));
    return -errno;
  }

  // Set permissions for the socket
  if (chmod(addr.sun_path, 0775) == -1) {
    QMMF_ERROR("%s: chmod failure - %s", __func__, strerror(errno));
    return -errno;
  }

  // Listen for incoming connections
  if (listen(socket_, 5) == -1) {
    QMMF_ERROR("%s: listen failure %s", __func__, strerror(errno));
    return -errno;
  }

  // Set the server socket to non-blocking mode
  int flags = fcntl(socket_, F_GETFL, 0);
  fcntl(socket_, F_SETFL, flags | O_NONBLOCK);

  run_ = true;
  socket_recv_buf_ = new char[kMaxSocketBufSize];

  QMMF_INFO("Server is listening...");
  return 0;
}

status_t RecorderService::ReadRequest(int socket, void *buffer, size_t size) {
  struct msghdr msg = {0};
  struct iovec io;
  char cmsgbuf[CMSG_SPACE(1024)] = {0};
  io.iov_base = buffer;
  io.iov_len = size;
  msg.msg_iov = &io;
  msg.msg_iovlen = 1;
  msg.msg_control = cmsgbuf;
  msg.msg_controllen = sizeof(cmsgbuf);

  ssize_t bytes_read = recvmsg(socket, &msg, 0);
  if (bytes_read == -1) {
    QMMF_ERROR("%s: Receive failed: %s", __func__, strerror(errno));
    return -errno;
  } else if (bytes_read == 0) {
    QMMF_WARN("%s: connection closed: %d", __func__, socket);
    CheckClientDeath(client_sockets_[socket]);
    return 0;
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

  if (bytes_read > 0) {
    QMMF_VERBOSE("%s: read %zd bytes from client socket: %d", __func__,
                 bytes_read, socket);
    return static_cast<status_t>(bytes_read);
  }

  return -EINVAL;
}

status_t RecorderService::SendResponse (int socket, void *buffer, size_t size) {
  ssize_t bytesSent = send(socket, buffer, size, 0);
  QMMF_VERBOSE("sendResponse bytes: %lu, size: %lu", bytesSent, size);
  if (bytesSent == -1) {
    QMMF_ERROR("%s: failed: %s", __func__, strerror(errno));
    close(socket);
    return -errno;
  }
  // TODO: Add death handling check

  return 0;
}

void RecorderService::ProcessRequest(int client_socket, RecorderClientReqMsg req_msg) {
  QMMF_VERBOSE("%s: received cmd:%s", __func__, req_msg.DebugString().c_str());

  RecorderClientRespMsg resp_msg;
  switch (req_msg.command()) {
  case RECORDER_SERVICE_CMDS::RECORDER_CONNECT: {
    uint32_t client_id;
    auto ret = Connect(nullptr, &client_id);
    resp_msg.set_command(RECORDER_SERVICE_CMDS::RECORDER_CONNECT);
    resp_msg.mutable_connect_resp()->set_client_id(client_id);
    resp_msg.set_status(ret);
    if (ret == 0) {
      client_sockets_[client_socket] = client_id;
    }
  } break;
  case RECORDER_SERVICE_CMDS::RECORDER_CALLBACK_SOCKET_READY: {
    uint32_t client_id = req_msg.callback_socket_ready().client_id();
    auto ret = SetupRemoteCallback(client_id);
    resp_msg.set_command(RECORDER_SERVICE_CMDS::RECORDER_CALLBACK_SOCKET_READY);
    resp_msg.set_status(ret);
  } break;
  case RECORDER_SERVICE_CMDS::RECORDER_DISCONNECT: {
    uint32_t client_id = req_msg.disconnect().client_id();
    auto ret = Disconnect(client_id);
    resp_msg.set_command(RECORDER_SERVICE_CMDS::RECORDER_DISCONNECT);
    resp_msg.set_status(ret);
  } break;
  case RECORDER_SERVICE_CMDS::RECORDER_START_CAMERA: {
    uint32_t client_id = req_msg.start_camera().client_id();
    uint32_t camera_id = req_msg.start_camera().camera_id();
    float framerate = req_msg.start_camera().framerate();
    bool enable_result_cb = req_msg.start_camera().enable_result_cb();
    const std::string extra_data = req_msg.start_camera().extra_params();
    CameraExtraParam extra_param(extra_data.c_str(), extra_data.size());

    auto ret = StartCamera(
        client_id, camera_id, framerate, extra_param, enable_result_cb);

    resp_msg.set_command(RECORDER_SERVICE_CMDS::RECORDER_START_CAMERA);
    resp_msg.set_status(ret);
  } break;
  case RECORDER_SERVICE_CMDS::RECORDER_STOP_CAMERA: {
    uint32_t client_id = req_msg.stop_camera().client_id();
    uint32_t camera_id = req_msg.stop_camera().camera_id();

    auto ret = StopCamera(client_id, camera_id);
    resp_msg.set_command(RECORDER_SERVICE_CMDS::RECORDER_STOP_CAMERA);
    resp_msg.set_status(ret);
  } break;
  case RECORDER_SERVICE_CMDS::RECORDER_CREATE_VIDEOTRACK:
  {
    uint32_t client_id = req_msg.create_video_track().client_id();
    uint32_t track_id = req_msg.create_video_track().track_id();

    VideoTrackParam video_param;
    video_param.camera_id = req_msg.create_video_track().video_params().camera_id();
    video_param.width = req_msg.create_video_track().video_params().width();
    video_param.height = req_msg.create_video_track().video_params().height();
    video_param.framerate = req_msg.create_video_track().video_params().framerate();
    video_param.format =
        static_cast<VideoFormat>(req_msg.create_video_track().video_params().format());
    video_param.rotation =
        static_cast<Rotation>(req_msg.create_video_track().video_params().rotation());
    video_param.xtrabufs = req_msg.create_video_track().video_params().xtrabufs();
    video_param.flags =
        static_cast<VideoFlags>(req_msg.create_video_track().video_params().flags());

    const std::string extra_data = req_msg.create_video_track().extra_params();
    VideoExtraParam extra_param(extra_data.c_str(), extra_data.size());

    auto ret = CreateVideoTrack(
        client_id, track_id, video_param, extra_param);
    // sending response
    resp_msg.set_command(RECORDER_SERVICE_CMDS::RECORDER_CREATE_VIDEOTRACK);
    resp_msg.set_status(ret);
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_DELETE_VIDEOTRACK:
  {
    uint32_t client_id = req_msg.delete_video_track().client_id();
    uint32_t track_id = req_msg.delete_video_track().track_id();

    auto ret = DeleteVideoTrack(client_id, track_id);
    // sending response
    resp_msg.set_command(RECORDER_SERVICE_CMDS::RECORDER_DELETE_VIDEOTRACK);
    resp_msg.set_status(ret);
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_START_VIDEOTRACKS:
  {
    uint32_t client_id = req_msg.start_video_tracks().client_id();
    std::unordered_set<uint32_t> track_ids;

    for (int i = 0; i < req_msg.start_video_tracks().id_size(); ++i) {
      track_ids.emplace(req_msg.start_video_tracks().id(i));
    }

    auto ret = StartVideoTracks (client_id, track_ids);

    // sending response
    resp_msg.set_command(RECORDER_SERVICE_CMDS::RECORDER_START_VIDEOTRACKS);
    resp_msg.set_status(ret);

    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_STOP_VIDEOTRACKS:
  {
    uint32_t client_id = req_msg.stop_video_tracks().client_id();
    std::unordered_set<uint32_t> track_ids;

    for (int i = 0; i < req_msg.stop_video_tracks().id_size(); ++i) {
      track_ids.emplace(req_msg.stop_video_tracks().id(i));
    }

    auto ret = StopVideoTracks (client_id, track_ids);

    // sending response
    resp_msg.set_command(RECORDER_SERVICE_CMDS::RECORDER_STOP_VIDEOTRACKS);
    resp_msg.set_status(ret);

    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_RETURN_TRACKBUFFER:
  {
    uint32_t client_id = req_msg.return_track_buffer().client_id();
    uint32_t track_id = req_msg.return_track_buffer().track_id();
    std::vector<BnBuffer> buffers;

    for (const auto& buffer: req_msg.return_track_buffer().buffers()) {
      BnBuffer buf;
      buf.ion_fd = buffer.ion_fd();
      buf.ion_meta_fd = buffer.ion_meta_fd();
      buf.img_id = buffer.img_id();
      buf.size  = buffer.size();
      buf.timestamp = buffer.timestamp();
      buf.seqnum = buffer.seqnum();
      buf.buffer_id = buffer.buffer_id();
      buf.flags = buffer.flags();
      buf.capacity = buffer.capacity();
      buffers.push_back(buf);
    }

    auto ret = ReturnTrackBuffer(client_id, track_id, buffers);
    return;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_SET_VIDEOTRACK_PARAMS: {
    const auto& msg = req_msg.set_video_track_param();
    const auto& data = msg.param();
    status_t ret = -EINVAL;

    if (msg.type() == VIDEO_PARAM_FRAMERATE && data.size() == sizeof(float)) {
      float fps;
      std::memcpy(&fps, data.data(), sizeof(fps));
      // The interval must not be zero and has to fit into 64 bits.
      if (std::isfinite(fps) && fps >= 1e-3f && fps <= 1000.0f) {
        ret = SetVideoTrackParam(msg.client_id(), msg.track_id(),
                                 VideoParam::kFrameRate, &fps, sizeof(fps));
      }
    }
    resp_msg.set_command(req_msg.command());
    resp_msg.set_status(ret);
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_GET_VENDOR_TAG_DESCRIPTOR:
  {
    std::shared_ptr<VendorTagDescriptor> desc;
    auto ret = GetVendorTagDescriptor(desc);

    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_GET_VENDOR_TAG_DESCRIPTOR);
    resp_msg.set_status(ret);
    if (ret == 0) {
      size_t size = desc->getBufferSize();
      QMMF_VERBOSE("%s: size: %lu", __func__, size);
      uint8_t *data = new uint8_t[size];

      if (!data) {
        QMMF_DEBUG("%s: Memory Allocation failed!", __func__);
        return;
      }

      desc->writeToBuffer (data, size);
      std::string *data_str = new std::string(reinterpret_cast<const char *>(data), size);
      resp_msg.mutable_get_vendor_tag_descriptor_resp()->set_allocated_descs(data_str);
      delete[] data;
      desc.reset();
    }
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_GET_CAMERA_CHARACTERISTICS:
  {
    uint32_t client_id = req_msg.get_camera_characteristics().client_id();
    uint32_t camera_id = req_msg.get_camera_characteristics().camera_id();
    CameraMetadata meta;

    auto ret = GetCameraCharacteristics (client_id, camera_id, meta);
    // sending response
    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_GET_CAMERA_CHARACTERISTICS);
    resp_msg.set_status(ret);
    const camera_metadata_t *meta_buffer = meta.getAndLock();
    uint32_t size = CameraMetadata::get_camera_metadata_compact_size(meta_buffer);
    std::string *data = new std::string;
    data->resize(size);
    auto copy_ptr = CameraMetadata::copy_camera_metadata (&data->at(0), data->size(), meta_buffer);
    if (copy_ptr) {
      resp_msg.mutable_get_camera_characteristics_resp()->set_allocated_meta(data);
    } else {
      QMMF_ERROR ("%s: Failed to copy metadata", __func__);
      resp_msg.set_status(-1);
    }
    meta.unlock(meta_buffer);
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_GET_CAMERA_STATIC_INFO:
  {
    uint32_t client_id = req_msg.get_cam_static_info().client_id();
    std::vector<CameraMetadata> meta;
    auto ret = GetCamStaticInfo (client_id, meta);

    // sending response
    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_GET_CAMERA_STATIC_INFO);
    resp_msg.set_status(ret);

    uint32_t size = meta.size();
    for (uint32_t i = 0; i < size; i++) {
      const camera_metadata_t *meta_buffer = meta[i].getAndLock();
      uint32_t size = CameraMetadata::get_camera_metadata_compact_size (meta_buffer);
      std::string *data =
          resp_msg.mutable_get_cam_static_info_resp()->add_caps();
      data->resize(size);
      CameraMetadata::copy_camera_metadata (&data->at(0), data->size(), meta_buffer);
      const_cast<CameraMetadata&>(meta[i]).unlock(meta_buffer);
    }
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_GET_CAMERA_PARAMS:
  {
    uint32_t client_id = req_msg.get_camera_param().client_id();
    uint32_t camera_id = req_msg.get_camera_param().camera_id();
    CameraMetadata meta;

    auto ret = GetCameraParam (client_id, camera_id, meta);

    // sending response
    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_GET_CAMERA_PARAMS);
    resp_msg.set_status(ret);
    const camera_metadata_t *meta_buffer = meta.getAndLock();
    uint32_t size = CameraMetadata::get_camera_metadata_compact_size(meta_buffer);
    std::string *data = new std::string;
    data->resize(size);
    auto copy_ptr = CameraMetadata::copy_camera_metadata (&data->at(0), data->size(), meta_buffer);
    if (copy_ptr) {
      resp_msg.mutable_get_camera_param_resp()->set_allocated_meta(data);
    } else {
      QMMF_ERROR ("%s: Failed to copy metadata", __func__);
      resp_msg.set_status(-1);
    }
    meta.unlock(meta_buffer);
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_SET_CAMERA_PARAMS:
  {

    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_SET_CAMERA_PARAMS);
    uint32_t client_id = req_msg.set_camera_param().client_id();
    uint32_t camera_id = req_msg.set_camera_param().camera_id();
    CameraMetadata meta;
    const std::string& data = req_msg.set_camera_param().meta();
    uint8_t *raw_buf = new uint8_t[data.size()];
    camera_metadata_t *meta_buffer =
        CameraMetadata::copy_camera_metadata (raw_buf, data.size(), reinterpret_cast<const camera_metadata_t *>(data.data()));
    if (meta_buffer) {
      meta.clear();
      meta.acquire(meta_buffer);
      auto ret = SetCameraParam (client_id, camera_id, meta);
      resp_msg.set_status(ret);
    } else {
      QMMF_ERROR ("%s: Failed to copy metadata", __func__);
      resp_msg.set_status(-1);
    }
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_SET_CAMERA_SESSION_PARAMS:
  {
    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_SET_CAMERA_SESSION_PARAMS);

    uint32_t client_id = req_msg.set_camera_session_param().client_id();
    uint32_t camera_id = req_msg.set_camera_session_param().camera_id();
    CameraMetadata meta;
    const std::string& data = req_msg.set_camera_session_param().meta();
    uint8_t *raw_buf = new uint8_t[data.size()];
    camera_metadata_t *meta_buffer =
        CameraMetadata::copy_camera_metadata (raw_buf, data.size(), reinterpret_cast<const camera_metadata_t *>(data.data()));
    if (meta_buffer) {
      meta.clear();
      meta.acquire(meta_buffer);
      auto ret = SetCameraSessionParam (client_id, camera_id, meta);
      resp_msg.set_status(ret);
    } else {
      QMMF_ERROR ("%s: Failed to copy metadata", __func__);
      resp_msg.set_status(-1);
    }
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_SET_VHDR:
  {
    uint32_t client_id, camera_id;
    int32_t mode;
    client_id = req_msg.set_vhdr().client_id();
    camera_id = req_msg.set_vhdr().camera_id();
    mode = req_msg.set_vhdr().mode();
    auto ret = SetVHDR(client_id, camera_id, mode);

    // sending response
    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_SET_VHDR);
    resp_msg.set_status(ret);
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_CAPTURE_IMAGE:
  {
    uint32_t client_id = req_msg.capture_image().client_id();
    uint32_t camera_id = req_msg.capture_image().camera_id();
    SnapshotType type = static_cast<SnapshotType>(req_msg.capture_image().type());
    uint32_t n_images = req_msg.capture_image().n_images();
    std::vector<CameraMetadata> meta_array;

    for (const auto &meta_proto: req_msg.capture_image().meta()) {
      CameraMetadata meta;
      uint8_t *raw_buf = new uint8_t[meta_proto.size()];
      camera_metadata_t *meta_buffer =
          CameraMetadata::copy_camera_metadata (raw_buf, meta_proto.size(), reinterpret_cast<const camera_metadata_t *>(meta_proto.data()));
      meta.clear();
      meta.acquire(meta_buffer);
      meta_array.push_back(meta);
    }

    auto ret = CaptureImage(client_id, camera_id,
                           static_cast<SnapshotType>(type), n_images,
                           meta_array);
    // sending response
    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_CAPTURE_IMAGE);
    resp_msg.set_status(ret);
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_DYNAMIC_CAPTURE_IMAGE:
  {
    uint32_t client_id = req_msg.dynamic_capture_image().client_id();
    uint32_t camera_id = req_msg.dynamic_capture_image().camera_id();
    SnapshotType type = static_cast<SnapshotType>(req_msg.dynamic_capture_image().type());
    uint32_t n_burst = req_msg.dynamic_capture_image().n_burst();

    // Deserialize pad_groups (ImageGroupType)
    ImageGroupType pad_group;
    for (const auto &group_proto : req_msg.dynamic_capture_image().pad_groups()) {
      std::vector<uint32_t> group;
      for (const auto &pad : group_proto.pads()) {
        group.push_back(pad);
      }
      pad_group.push_back(group);
    }

    // Deserialize metadata array
    std::vector<CameraMetadata> meta_array;
    for (const auto &meta_proto: req_msg.dynamic_capture_image().meta()) {
      CameraMetadata meta;
      uint8_t *raw_buf = new uint8_t[meta_proto.size()];
      camera_metadata_t *meta_buffer =
          CameraMetadata::copy_camera_metadata (raw_buf, meta_proto.size(),
              reinterpret_cast<const camera_metadata_t *>(meta_proto.data()));
      meta.clear();
      meta.acquire(meta_buffer);
      meta_array.push_back(meta);
    }

    auto ret = CaptureImage(client_id, camera_id, pad_group,
                           static_cast<SnapshotType>(type), n_burst,
                           meta_array);
    // sending response
    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_DYNAMIC_CAPTURE_IMAGE);
    resp_msg.set_status(ret);
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_CONFIG_IMAGECAPTURE:
  {
    uint32_t client_id, camera_id, image_id;
    client_id = req_msg.config_image_capture().client_id();
    camera_id = req_msg.config_image_capture().camera_id();
    image_id = req_msg.config_image_capture().image_id();
    ImageParam image_param;
    image_param.mode =
        static_cast<ImageMode>(req_msg.config_image_capture().image_param().mode());
    image_param.width = req_msg.config_image_capture().image_param().width();
    image_param.height = req_msg.config_image_capture().image_param().height();
    image_param.format =
        static_cast<ImageFormat>(req_msg.config_image_capture().image_param().format());
    image_param.rotation =
        static_cast<Rotation>(req_msg.config_image_capture().image_param().rotation());
    image_param.quality = req_msg.config_image_capture().image_param().quality();

    const std::string extra_param = req_msg.config_image_capture().extra_param();
    ImageExtraParam xtraparam(extra_param.c_str(), extra_param.size());
    auto ret = ConfigImageCapture(client_id, camera_id, image_id, image_param, xtraparam);

    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_CONFIG_IMAGECAPTURE);
    resp_msg.set_status(ret);
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_CANCEL_IMAGECAPTURE:
  {
    uint32_t client_id, camera_id, image_id;
    bool cache;
    client_id = req_msg.cancel_image_capture().client_id();
    camera_id = req_msg.cancel_image_capture().camera_id();
    image_id = req_msg.cancel_image_capture().image_id();
    cache = req_msg.cancel_image_capture().cache();
    auto ret = CancelCaptureImage(client_id, camera_id, image_id, cache);
    // sending response
    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_CANCEL_IMAGECAPTURE);
    resp_msg.set_status(ret);
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_RETURN_IMAGECAPTURE_BUFFER:
  {
    uint32_t client_id, camera_id, buffer_id;
    client_id = req_msg.return_image_capture_buffer().client_id();
    camera_id = req_msg.return_image_capture_buffer().camera_id();
    buffer_id = req_msg.return_image_capture_buffer().buffer_id();
    auto ret = ReturnImageCaptureBuffer(client_id, camera_id, buffer_id);

    // sending response
    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_RETURN_IMAGECAPTURE_BUFFER);
    resp_msg.set_status(ret);
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_GET_DEFAULT_CAPTURE_PARAMS:
  {
    uint32_t client_id = req_msg.get_default_capture_param().client_id();
    uint32_t camera_id = req_msg.get_default_capture_param().camera_id();

    CameraMetadata meta;
    auto ret = GetDefaultCaptureParam(client_id, camera_id, meta);

    // sending response
    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_GET_DEFAULT_CAPTURE_PARAMS);
    resp_msg.set_status(ret);
    const camera_metadata_t *meta_buffer = meta.getAndLock();
    uint32_t size = CameraMetadata::get_camera_metadata_compact_size(meta_buffer);
    std::string *data = new std::string;
    data->resize(size);
    auto copy_ptr = CameraMetadata::copy_camera_metadata (&data->at(0), data->size(), meta_buffer);
    if (copy_ptr) {
      resp_msg.mutable_get_default_capture_param_resp()->set_allocated_meta(data);
    } else {
      QMMF_ERROR ("%s: Failed to copy metadata", __func__);
      resp_msg.set_status(-1);
    }
    meta.unlock(meta_buffer);
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_GET_SUPPORTED_INTERFACE_VER:
  {
    // sending response
    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_GET_SUPPORTED_INTERFACE_VER);
    resp_msg.set_status(0);

    // Add here MD5 sums of more supported qmmf.proto contents
    resp_msg.mutable_get_supported_interface_ver_resp()->
        add_vers(QMMF_CURRENT_INTERFACE_VER);
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_GET_OFFLINE_CAMERA_PARAMS: {
    const auto &msg = req_msg.get_offline_camera_params();
    uint32_t client_id = msg.client_id();

    OfflineCameraInputParams in_params{};

    int n_cam = std::min<int>(2, msg.in_params().camera_id_size());
    for (int i = 0; i < n_cam; ++i) {
      in_params.camera_id[i] = msg.in_params().camera_id(i);
    }
    in_params.width = msg.in_params().width();
    in_params.height = msg.in_params().height();

    OfflineCameraOutputParams out_params{};

    status_t st = GetOfflineParams(client_id, in_params, out_params);
    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_GET_OFFLINE_CAMERA_PARAMS);
    resp_msg.set_status(st);
    if (st == 0) {
      auto *out_msg = resp_msg.mutable_get_offline_camera_params_resp()
                          ->mutable_out_params();
      out_msg->set_size(out_params.size);
    }
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_CREATE_OFFLINE_CAMERA: {
    const auto &msg = req_msg.create_offline_camera();
    uint32_t client_id = msg.client_id();
    const auto &p = msg.params();

    OfflineCameraCreateParams params{};

    int n_cam = std::min<int>(2, p.camera_id_size());
    for (int i = 0; i < n_cam; ++i) {
      params.camera_id[i] = p.camera_id(i);
    }

    params.in_buffer.width = p.in_buffer().width();
    params.in_buffer.height = p.in_buffer().height();
    params.in_buffer.format =
        static_cast<qmmf::recorder::VideoFormat>(p.in_buffer().format());

    params.out_buffer.width = p.out_buffer().width();
    params.out_buffer.height = p.out_buffer().height();
    params.out_buffer.format =
        static_cast<qmmf::recorder::VideoFormat>(p.out_buffer().format());

    params.process_mode = static_cast<uint32_t>(p.process_mode());

    status_t st = CreateOfflineProcess(client_id, params);
    resp_msg.set_command(RECORDER_SERVICE_CMDS::RECORDER_CREATE_OFFLINE_CAMERA);
    resp_msg.set_status(st);
    break;
  }
  case RECORDER_SERVICE_CMDS::RECORDER_PROCESS_OFFLINE_CAMERA: {
    const auto &msg = req_msg.process_offline_camera();
    uint32_t client_id = msg.client_id();
    const auto &p = msg.process_params();

    // Build BnBuffer wrappers for the input/output buffers.
    BnBuffer in_buf0{};
    BnBuffer in_buf1{};
    BnBuffer out_buf{};

    in_buf0.ion_fd = -1;
    in_buf1.ion_fd = -1;
    out_buf.ion_fd = -1;
    in_buf0.buffer_id = -1;
    in_buf1.buffer_id = -1;
    out_buf.buffer_id = -1;

    if (p.in_buf_fd_size() > 0) {
      in_buf0.ion_fd = fds_[0];
      in_buf0.buffer_id = p.in_buf_fd(0);
    }

    out_buf.ion_fd = fds_[1];
    out_buf.buffer_id = p.out_buf_fd();

    CameraMetadata meta;
    const std::string &m = p.meta();
    if (!m.empty()) {
      uint8_t *raw_buf = new uint8_t[m.size()];
      camera_metadata_t *meta_buf =
          ::qmmf::CameraMetadata::copy_camera_metadata(
              raw_buf, m.size(),
              reinterpret_cast<const camera_metadata_t *>(m.data()));
      if (meta_buf) {
        meta.acquire(meta_buf);
      } else {
        delete[] raw_buf;
      }
    }

    status_t st =
        ProcOfflineProcess(client_id, in_buf0, in_buf1, out_buf, meta);
    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_PROCESS_OFFLINE_CAMERA);
    resp_msg.set_status(st);
    break;
  }

  case RECORDER_SERVICE_CMDS::RECORDER_DESTROY_OFFLINE_CAMERA: {
    const auto &msg = req_msg.destroy_offline_camera();
    uint32_t client_id = msg.client_id();

    status_t st = DestroyOfflineProcess(client_id);
    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_DESTROY_OFFLINE_CAMERA);
    resp_msg.set_status(st);
    break;
  }

  case RECORDER_SERVICE_CMDS::RECORDER_GET_FEATURE_CAPABILITIES: {
    QMMF_DEBUG("%s: RECORDER_GET_FEATURE_CAPABILITIES", __func__);

    uint32_t client_id = req_msg.get_feature_caps().client_id();

    FeatureCapabilityMap caps;
    auto ret = GetFeatureCapabilities(client_id, caps);

    resp_msg.set_command(
        RECORDER_SERVICE_CMDS::RECORDER_GET_FEATURE_CAPABILITIES);
    resp_msg.set_status(ret);

    if (ret == 0) {
      for (auto& [key, cap] : caps) {
        auto* entry = resp_msg.mutable_get_feature_caps_resp()->add_entries();
        entry->set_key(static_cast<int32_t>(key));
        entry->set_type(static_cast<int32_t>(cap.type));
        switch (cap.type) {
          case TYPE_BOOL:  entry->set_bool_value(cap.bool_value);   break;
          case TYPE_INT32: entry->set_int_value(cap.int_value);     break;
          case TYPE_FLOAT: entry->set_float_value(cap.float_value); break;
          default: break;
        }
      }
      QMMF_INFO("%s: Serialized %zu feature capability entries",
                __func__, caps.size());
    }
    break;
  }
  default:
    QMMF_WARN ("%s: cmd: %u, Not sending.", __func__, req_msg.command());
    break;
  }

  auto size = resp_msg.ByteSizeLong();
  auto offset = 4;  // Reserve 4 bytes for message size
  auto buf_size = size + offset;
  std::vector<uint8_t> buffer(buf_size,0);
  if (buffer.size() >= 4) {
    std::memcpy(buffer.data(),&size , sizeof(uint32_t));
  }
  resp_msg.SerializeToArray(buffer.data()+offset, size);

  if (SendResponse(client_socket, buffer.data(), buf_size) > 0)
    QMMF_INFO("%s: sent cmd:%u bytes:%lu", __func__,  resp_msg.command(), buf_size);
}

void RecorderService::ParseRequest(int client_socket,
                                   char* recv_buf,
                                   size_t size) {
  size_t buf_size = size;
  auto buf_ptr = recv_buf;
  while (buf_size > 0) {
    QMMF_VERBOSE("%s: buf_size: %ld", __func__, buf_size);
    uint32_t msg_size = *(reinterpret_cast<uint32_t *>(buf_ptr));
    // Moving past the size
    buf_ptr += 4;
    QMMF_VERBOSE("%s: msg_size: %d", __func__, msg_size);
    RecorderClientReqMsg msg;
    msg.ParseFromArray(buf_ptr, msg_size);
    // Enqueue request for processing
    thread_pool_.Enqueue(
        [msg, this, client_socket] { ProcessRequest(client_socket, msg); },
        TASK_PRIORITY::NORMAL);
    QMMF_VERBOSE("%s: Enqueued cmd: %d", __func__, msg.command());
    buf_ptr += msg_size;
    buf_size -= (msg_size + 4);
  }
}

void RecorderService::MainLoop() {
  while (run_) {
    fd_set read_fds;
    FD_ZERO(&read_fds);
    FD_SET(socket_, &read_fds);
    int max_socket = socket_;

    // Add all active clients to the monitoring list
    for (const auto& [socket, id]: client_sockets_) {
      FD_SET(socket, &read_fds);
      max_socket = std::max(max_socket, socket);
    }

    // Use select to wait for socket activity
    if (select(max_socket + 1, &read_fds, nullptr, nullptr, nullptr) == -1) {
      QMMF_ERROR("%s: select failure %s", __func__, strerror(errno));
      break;
    }

    // Check if a new client is trying to connect
    if (FD_ISSET(socket_, &read_fds)) {
      int client_socket = accept(socket_, nullptr, nullptr);
      if (client_socket != -1) {
        client_sockets_.emplace(client_socket, 0);
        QMMF_INFO("%s: new client(%d) connected", __func__, client_socket);
      }
    }

    // Check for incoming data on client sockets
    auto it = client_sockets_.begin();
    while (it != client_sockets_.end()) {
      int client_socket = it->first;
      if (FD_ISSET(client_socket, &read_fds)) {

        QMMF_VERBOSE("%s: Waiting for data from client(%d)",
                  __func__, client_socket);

        auto bytes_read =
            ReadRequest(client_socket, socket_recv_buf_, kMaxSocketBufSize);
        if (bytes_read <= 0) {
          FD_CLR(client_socket, &read_fds);
          QMMF_INFO("%s: remove client(%d)", __func__, client_socket);
          close(client_socket);
          it = client_sockets_.erase(it);
          continue;
        }
        // Deserialize the received data using protobuf
        ParseRequest(client_socket, socket_recv_buf_, bytes_read);
        memset(socket_recv_buf_, 0, bytes_read);
        fds_.clear();
      }
      ++it;
    }
  }
}

status_t RecorderService::SetupRemoteCallback(const uint32_t client_id) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);

  std::shared_ptr<IRecorderServiceCallback> service_cb =
      std::make_shared<RecorderServiceCallbackProxy> ();
  if (!service_cb) {
    QMMF_ERROR("%s: Unable to create service callback proxy!", __func__);
    return -ENODEV;
  }

  auto ret = service_cb->Init(client_id);
  if (ret != 0) {
    QMMF_ERROR("%s: service callback proxy init failed", __func__);
    return ret;
  }

  std::shared_ptr<RemoteCallBack> remote_callback =
      std::make_shared<RemoteCallBack>(client_id, service_cb);
  if (!remote_callback) {
      QMMF_ERROR("%s: Unable to allocate remote callback!", __func__);
      return -ENODEV;
  }

  remote_cb_list_.emplace(client_id, remote_callback);

  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);

  return 0;
}

status_t RecorderService::Connect(const std::shared_ptr<IRecorderServiceCallback>&
                                  service_cb,
                                  uint32_t* client_id) {

  QMMF_DEBUG("%s: Enter ", __func__);
  QMMF_KPI_DETAIL();
  status_t ret;

  std::lock_guard<std::mutex> lock(lock_);

  if (!recorder_) {
    recorder_.reset(RecorderImpl::CreateRecorder());
    if (!recorder_) {
      QMMF_ERROR("%s: Can't create Recorder Instance!!", __func__);
      return -ENOMEM;
    }
    std::function< const std::shared_ptr<RemoteCallBack>& (uint32_t id)>
      remote_cb_handle = [&] (uint32_t id) ->  std::shared_ptr<RemoteCallBack>& {
        QMMF_VERBOSE("%s: Client(%u): RemoteCallback request!",
                      __func__, id);
        assert(remote_cb_list_.count(id) != 0);
        return remote_cb_list_[id];
    };
    ret = recorder_->Init(remote_cb_handle);
    if (ret != 0) {
      QMMF_ERROR("%s: Recorder initialization failed!", __func__);
      recorder_.reset();
      return ret;
    }
  }

  ret = GetUniqueClientID(client_id);
  if (ret != 0) {
    QMMF_ERROR("%s: Too many active clients (255)!", __func__);
    return ret;
  }

  active_client_ids_.insert(*client_id);

  recorder_->RegisterClient(*client_id);

  NotifyClientDeath notify_death = [this, capture_client_id = *client_id] {
      ClientDeathHandler(capture_client_id);
  };

  std::shared_ptr<DeathNotifier> death_notifier =
      std::make_shared<DeathNotifier>(notify_death);
  if (!death_notifier.get()) {
    QMMF_ERROR("%s: Unable to allocate death notifier!", __func__);
    active_client_ids_.erase(*client_id);
    return -ENODEV;
  }

  death_notifier_list_.emplace(*client_id, death_notifier);

  QMMF_INFO("%s: Service is connected with client (%d)", __func__, *client_id);

  QMMF_DEBUG("%s: Exit client_id(%d)", __func__, *client_id);
  return ret;
}

#endif // HAVE_BINDER

status_t RecorderService::Disconnect(uint32_t client_id) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);
  QMMF_KPI_DETAIL();
  std::lock_guard<std::mutex> lock(lock_);

  if (!recorder_) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  if (death_notifier_list_.count(client_id) == 0) {
    QMMF_ERROR("%s: Death notifier for client id %d does not exist!",
        __func__, client_id);
    return -EINVAL;
  }

  if (remote_cb_list_.count(client_id) == 0) {
    QMMF_ERROR("%s: Remote callback for client id %d does not exist!",
        __func__, client_id);
    return -EINVAL;
  }

  recorder_->DeRegisterClient(client_id, true);

#ifdef HAVE_BINDER
  sp<DeathNotifier> notifier = death_notifier_list_[client_id];
  sp<RemoteCallBack> callback = remote_cb_list_[client_id];

  IInterface::asBinder(callback->getRemoteClient())->unlinkToDeath(notifier);
#endif // HAVE_BINDER

  death_notifier_list_.erase(client_id);
  remote_cb_list_.erase(client_id);
#ifndef HAVE_BINDER
  active_client_ids_.erase(client_id);
#endif

  if (death_notifier_list_.empty() && remote_cb_list_.empty()) {
    if (recorder_) {
      QMMF_INFO("%s: No client is connected! de-init the recorder!", __func__);
      recorder_->DeInit();
      recorder_.reset();
    }
  }

  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::StartCamera(const uint32_t client_id,
                                      const uint32_t camera_id,
                                      const float framerate,
                                      const CameraExtraParam& extra_param,
                                      bool enable_result_cb) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);
  QMMF_KPI_DETAIL();

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -EINVAL;
  }

  auto ret = recorder_->StartCamera(client_id, camera_id, framerate,
                                    extra_param,
                                    enable_result_cb);
  if(ret != 0) {
    QMMF_ERROR("%s: Can't start Camera!!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::StopCamera(const uint32_t client_id,
                                     const uint32_t camera_id) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);
  QMMF_KPI_DETAIL();

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->StopCamera(client_id, camera_id);
  if(ret != 0) {
    QMMF_ERROR("%s: Can't Stop Camera!!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::CreateVideoTrack(const uint32_t client_id,
                                           const uint32_t track_id,
                                           const VideoTrackParam& param,
                                           const VideoExtraParam& xtraparam) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);
  QMMF_KPI_DETAIL();

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  uint32_t id = track_id & 0xffff0000;
  if (id > 0) {
    QMMF_INFO("%s: track_id should be 16 bit number!", __func__);
    return -EINVAL;
  }

  auto ret = recorder_->CreateVideoTrack(client_id, track_id, param, xtraparam);

  if (ret != 0) {
    QMMF_INFO("%s: CreateVideoTrackWithExtraParam failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::DeleteVideoTrack(const uint32_t client_id,
                                           const uint32_t track_id) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);
  QMMF_KPI_DETAIL();

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->DeleteVideoTrack(client_id, track_id);
  if (ret != 0) {
    QMMF_INFO("%s: DeleteVideoTrack failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::StartVideoTracks(
    const uint32_t client_id,
    const std::unordered_set<uint32_t>& track_ids) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);
  QMMF_KPI_DETAIL();

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->StartVideoTracks(client_id, track_ids);
  if (ret != 0) {
    QMMF_ERROR("%s: StartVideoTracks failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::StopVideoTracks(
    const uint32_t client_id,
    const std::unordered_set<uint32_t>& track_ids) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);
  QMMF_KPI_DETAIL();

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->StopVideoTracks(client_id, track_ids);
  if (ret != 0) {
    QMMF_ERROR("%s: StopVideoTracks failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::ReturnTrackBuffer(const uint32_t client_id,
                                            const uint32_t track_id,
                                            std::vector<BnBuffer> &buffers) {

  QMMF_VERBOSE("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->ReturnTrackBuffer(client_id, track_id, buffers);
  if (ret != 0) {
    QMMF_INFO("%s: ReturnTrackBuffer failed!", __func__);
    return -EINVAL;
  }
  QMMF_VERBOSE("%s: Exit client_id(%d)", __func__, client_id);
  return ret;
}

status_t RecorderService::SetVideoTrackParam(const uint32_t client_id,
                                             const uint32_t track_id,
                                             VideoParam type,
                                             void *param,
                                             size_t size) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->SetVideoTrackParam(client_id, track_id, type,
                                           param, size);
  if (ret != 0) {
    QMMF_ERROR("%s: SetVideoTrackParam failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::CaptureImage(
    const uint32_t client_id, const uint32_t camera_id,
    const ImageGroupType &pad_group,
    const SnapshotType type, const uint32_t n_burst,
    const std::vector<CameraMetadata> &meta) {
  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->CaptureImage(client_id, camera_id, pad_group,
                                            type, n_burst, meta);
  if (ret != 0) {
    QMMF_ERROR("%s: CaptureImage failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::CaptureImage(const uint32_t client_id,
                                       const uint32_t camera_id,
                                       const SnapshotType type,
                                       const uint32_t n_images,
                                       const std::vector<CameraMetadata> &meta) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->CaptureImage(client_id, camera_id, type, n_images, meta);
  if (ret != 0) {
    QMMF_ERROR("%s: CaptureImage failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::ConfigImageCapture(const uint32_t client_id,
                                             const uint32_t camera_id,
                                             const uint32_t image_id,
                                             const ImageParam &param,
                                             const ImageExtraParam &xtrapram) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->ConfigImageCapture(client_id, camera_id, image_id,
                                           param, xtrapram);
  if (ret != 0) {
    QMMF_ERROR("%s: ConfigImageCapture failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::CancelCaptureImage(const uint32_t client_id,
                                             const uint32_t camera_id,
                                             const uint32_t image_id,
                                             const bool cache) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->CancelCaptureImage(client_id, camera_id, image_id,
                                           cache);
  if (ret != 0) {
    QMMF_ERROR("%s: CancelCaptureImage failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}


status_t RecorderService::ReturnImageCaptureBuffer(const uint32_t client_id,
                                                   const uint32_t camera_id,
                                                   const int32_t buffer_id) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->ReturnImageCaptureBuffer(client_id, camera_id,
                                                 buffer_id);
  if (ret != 0) {
    QMMF_ERROR("%s: ReturnImageCaptureBuffer failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::SetCameraParam(const uint32_t client_id,
                                         const uint32_t camera_id,
                                         const CameraMetadata &meta) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->SetCameraParam(client_id, camera_id, meta);
  if (ret != 0) {
    QMMF_ERROR("%s: SetCameraParam failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::GetCameraParam(const uint32_t client_id,
                                         const uint32_t camera_id,
                                         CameraMetadata &meta) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->GetCameraParam(client_id, camera_id, meta);
  if (ret != 0) {
    QMMF_ERROR("%s: GetCameraParam failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::SetCameraSessionParam(const uint32_t client_id,
                                                const uint32_t camera_id,
                                                const CameraMetadata &meta) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->SetCameraSessionParam(client_id, camera_id, meta);
  if (ret != 0) {
    QMMF_ERROR("%s: SetCameraSessionParam failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::SetVHDR(const uint32_t client_id,
                                     const uint32_t camera_id,
                                     const int32_t mode) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->SetVHDR(client_id, camera_id, mode);
  if (ret != 0) {
    QMMF_ERROR("%s: GetCameraParam failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::SetSHDR(const uint32_t client_id,
                                     const uint32_t camera_id,
                                     const bool enable) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->SetSHDR(client_id, camera_id, enable);
  if (ret != 0) {
    QMMF_ERROR("%s: GetCameraParam failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::GetDefaultCaptureParam(const uint32_t client_id,
                                                 const uint32_t camera_id,
                                                 CameraMetadata &meta) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->GetDefaultCaptureParam(client_id, camera_id, meta);
  if (ret != 0) {
    QMMF_ERROR("%s: GetDefaultCaptureParam failed!", __func__);
    return ret;
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::GetCamStaticInfo(const uint32_t client_id,
                                           std::vector<CameraMetadata> &meta) {

  QMMF_DEBUG("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->GetCamStaticInfo(client_id, meta);
  if (ret != 0) {
    QMMF_ERROR("%s: GetCamStaticInfo failed!", __func__);
    return ret;
  }
  QMMF_DEBUG("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::GetCameraCharacteristics(const uint32_t client_id,
                                                   const uint32_t camera_id,
                                                   CameraMetadata &meta) {

  QMMF_DEBUG("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->GetCameraCharacteristics(client_id, camera_id, meta);
  if (ret != 0) {
    QMMF_ERROR("%s: GetCameraCharacteristics failed!", __func__);
    return ret;
  }
  QMMF_DEBUG("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::GetOfflineParams(const uint32_t client_id,
                                           const OfflineCameraInputParams &in_params,
                                           OfflineCameraOutputParams &out_params) {
  QMMF_INFO("%s:Enter client_id(%d)", __func__, client_id);
  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }
  auto ret = recorder_->GetOfflineParams(client_id, in_params, out_params);
  if (ret != 0) {
    QMMF_ERROR("%s: Can't get OfflineCameraParams!", __func__);
  }
  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return ret;
}

status_t RecorderService::CreateOfflineProcess(
                                  const uint32_t client_id,
                                  const OfflineCameraCreateParams &params) {

  QMMF_INFO("%s:Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }
  auto ret = recorder_->CreateOfflineProcess(client_id, params);
  if (ret != 0) {
    QMMF_ERROR("%s: Can't create Offline Proc PostProcessor!", __func__);
    return ret;
  }

  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return ret;
}

status_t RecorderService::ProcOfflineProcess(const uint32_t client_id,
                                             const BnBuffer& in_buf0,
                                             const BnBuffer& in_buf1,
                                             const BnBuffer& out_buf,
                                             const CameraMetadata& meta) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->ProcOfflineProcess(client_id, in_buf0, in_buf1, out_buf, meta);
  if (ret != 0) {
    QMMF_ERROR("%s: Submitting request failed", __func__);
    return ret;
  }

  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);

  return ret;
}

status_t RecorderService::DestroyOfflineProcess(const uint32_t client_id) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }
  auto ret = recorder_->DestroyOfflineProcess(client_id);
  if (ret != 0) {
    QMMF_ERROR("%s: Destroy failed", __func__);
    return ret;
  }

  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);

  return ret;
}

void RecorderService::ClientDeathHandler(const uint32_t client_id) {
  QMMF_INFO("%s: client_id(%d) died in battle!", __func__, client_id);
  // Internal disconnect, it would trigger resource cleanup belongs to died
  // client.
  DisconnectInternal(client_id);
}

bool RecorderService::IsRecorderInitialized() {

  std::lock_guard<std::mutex> lock(lock_);
  return (recorder_) ? true : false;
}

status_t RecorderService::DisconnectInternal(const uint32_t client_id) {

  QMMF_INFO("%s: Enter client_id(%d)", __func__, client_id);
  std::lock_guard<std::mutex> lock(lock_);

  if (!recorder_) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  if (death_notifier_list_.count(client_id) == 0) {
    QMMF_ERROR("%s: Death notifier for client id %d does not exist!",
        __func__, client_id);
    return -EINVAL;
  }

  if (remote_cb_list_.count(client_id) == 0) {
    QMMF_ERROR("%s: Remote callback for client id %d does not exist!",
        __func__, client_id);
    return -EINVAL;
  }

  // Forceful cleanup.
  recorder_->DeRegisterClient(client_id, true);
#ifdef HAVE_BINDER
  sp<DeathNotifier> notifier = death_notifier_list_[client_id];
  sp<RemoteCallBack> callback = remote_cb_list_[client_id];

  IInterface::asBinder(callback->getRemoteClient())->unlinkToDeath(notifier);
#endif
  death_notifier_list_.erase(client_id);
  remote_cb_list_.erase(client_id);
#ifndef HAVE_BINDER
  active_client_ids_.erase(client_id);
#endif

  if (death_notifier_list_.empty() && remote_cb_list_.empty()) {
    if (recorder_) {
      QMMF_INFO("%s: No client is connected! de-init the recorder!", __func__);
      recorder_->DeInit();
      recorder_.reset();
    }
  }

  QMMF_INFO("%s: Exit client_id(%d)", __func__, client_id);
  return 0;
}

status_t RecorderService::GetFeatureCapabilities(const uint32_t client_id,
                                                 FeatureCapabilityMap& capabilities) {
  QMMF_DEBUG("%s: Enter client_id(%u)", __func__, client_id);

  if (!IsRecorderInitialized()) {
    QMMF_ERROR("%s: Recorder not initialized!", __func__);
    return -ENODEV;
  }

  auto ret = recorder_->GetFeatureCapabilities(client_id, capabilities);
  if (ret != 0) {
    QMMF_ERROR("%s: GetFeatureCapabilities failed!", __func__);
  }
  QMMF_DEBUG("%s: Exit client_id(%u)", __func__, client_id);
  return ret;
}

status_t RecorderService::GetVendorTagDescriptor(std::shared_ptr<VendorTagDescriptor> &desc) {

  desc = VendorTagDescriptor::getGlobalVendorTagDescriptor();
  return (desc == nullptr) ? -EINVAL : 0;
}

status_t RecorderService::GetUniqueClientID(uint32_t *client_id) {

  for (uint32_t id = 1; id <= 0xFF; id++) {
#ifdef HAVE_BINDER
    if (remote_cb_list_.count(id) == 0) {
#else
    if (active_client_ids_.count(id) == 0) {
#endif
      *client_id = id;
      return 0;
    }
  }
  return -EINVAL;
}

#ifndef HAVE_BINDER
 void RecorderService::CheckClientDeath (const uint32_t client_id) {
  QMMF_INFO("%s: Enter ", __func__);

  if (death_notifier_list_.count(client_id) != 0) {
    death_notifier_list_[client_id]->ClientDied();
  }
  QMMF_INFO("%s: Exit ", __func__);
 }

status_t RecorderServiceCallbackProxy::Init (uint32_t client_id) {
  QMMF_INFO("%s: Enter ", __func__);

  std::stringstream ss;
  ss << "/run/cam_server/le_cam_client." << client_id << ".sock";
  std::string socket_path = ss.str();

  QMMF_INFO("Connecting to... %s", socket_path.c_str());

  // Create a socket
  callback_socket_ = socket(AF_UNIX, SOCK_STREAM, 0);
  if (callback_socket_ == -1) {
    QMMF_ERROR("Callback socket failure %s", strerror(errno));
    return -errno;
  }

  // Set up server address
  struct sockaddr_un server_addr;
  server_addr.sun_family = AF_UNIX;
  auto size = socket_path.size();
  snprintf(server_addr.sun_path, size+1, "%s", socket_path.c_str());
  server_addr.sun_path[size+1] = '\0';

  // Connect to the server
  if (connect(callback_socket_, (struct sockaddr *)&server_addr,
              sizeof(server_addr)) == -1) {
    QMMF_ERROR("Callback socket connect failure %s", strerror(errno));
    close(callback_socket_);
    return -errno;
  }

  client_id_ = client_id;
  QMMF_INFO("%s: Exit client_id(%d) (0x%x)", __func__, client_id_, client_id_);
  return 0;
}

void RecorderServiceCallbackProxy::SendCallbackData(RecorderClientCallbacksAsync& message) {
  QMMF_DEBUG("%s Enter", __func__);

  uint8_t offset = 4;  // Reserve 4 bytes for message size
  auto msg_size = message.ByteSizeLong();
  auto buf_size = msg_size + offset;

  std::vector<int32_t> fds;
  struct msghdr msg = {0};
  struct iovec io = {0};
  struct cmsghdr *cmsg = nullptr;

  // Allocate buffer
  std::unique_ptr<uint8_t[]> buffer(new (std::nothrow) uint8_t[buf_size]);
  if (!buffer) {
    QMMF_ERROR("%s: Memory allocation failed!", __func__);
    return;
  }

  // Collect file descriptors based on message type
  switch (message.cmd()) {
    case RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_SNAPSHOT_DATA: {
      NotifySnapshotDataMsg data = message.snapshot_data();
      if (data.buffer().ion_fd() != -1)
        fds.push_back(data.buffer().ion_fd());
      if (data.buffer().ion_meta_fd() != -1)
        fds.push_back(data.buffer().ion_meta_fd());
      break;
    }
    case RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_VIDEO_TRACK_DATA: {
      NotifyVideoTrackDataMsg data = message.video_track_data();
      for (auto &&b_data : data.buffers()) {
        if (b_data.ion_fd() != -1)
          fds.push_back(b_data.ion_fd());
        if (b_data.ion_meta_fd() != -1)
          fds.push_back(b_data.ion_meta_fd());
      }
      break;
    }
  }

  // Write message size prefix
  *reinterpret_cast<uint32_t*>(buffer.get()) = msg_size;

  // Serialize message
  if (!message.SerializeToArray(buffer.get() + offset, msg_size)) {
    QMMF_ERROR("%s: Failed to serialize message", __func__);
    return;
  }

  // Prepare iovec
  io.iov_base = buffer.get();
  io.iov_len = buf_size;
  msg.msg_iov = &io;
  msg.msg_iovlen = 1;

  // Prepare control message for file descriptors
  std::vector<char> cmsgbuf;
  if (!fds.empty()) {
    cmsgbuf.resize(CMSG_SPACE(fds.size() * sizeof(int32_t)));
    msg.msg_control = cmsgbuf.data();
    msg.msg_controllen = cmsgbuf.size();

    cmsg = CMSG_FIRSTHDR(&msg);
    cmsg->cmsg_level = SOL_SOCKET;
    cmsg->cmsg_type = SCM_RIGHTS;
    cmsg->cmsg_len = CMSG_LEN(fds.size() * sizeof(int32_t));
    std::memcpy(CMSG_DATA(cmsg), fds.data(), fds.size() * sizeof(int32_t));
  }

  // Send message
  ssize_t bytes_sent = sendmsg(callback_socket_, &msg, MSG_NOSIGNAL);
  if (bytes_sent == -1) {
    QMMF_ERROR("%s: sendmsg failed: %s", __func__, strerror(errno));
    close(callback_socket_);
  } else {
    QMMF_DEBUG("%s: Sent %zd bytes (expected %lu)", __func__, bytes_sent, buf_size);
  }

  QMMF_DEBUG("%s Exit", __func__);
}

void RecorderServiceCallbackProxy::NotifyRecorderEvent(EventType event, void *payload, size_t size) {

  QMMF_DEBUG("%s Enter ", __func__);
  RecorderClientCallbacksAsync async_msg;
  async_msg.set_cmd(RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_EVENT);
  NotifyRecorderEventMsg *event_msg = async_msg.mutable_recorder_event();
  event_msg->set_type(static_cast<EventTypeMsg>(event));
  std::string *data = new std::string(
    reinterpret_cast<const char*>(payload), size);
  event_msg->set_allocated_event_msg(data);

  if (REMAP_ALL_BUFFERS == static_cast<uint32_t>(event)) {
    std::lock_guard<std::mutex> l(track_buffers_lock_);
    for (auto& iter : track_buffers_map_) {
      uint32_t track_id = iter.first;
      track_buffers_map_.erase(track_id);
    }
  }

  SendCallbackData(async_msg);

  QMMF_DEBUG("%s Exit ", __func__);
}

void RecorderServiceCallbackProxy::NotifySnapshotData(uint32_t camera_id, uint32_t imgcount,
                        BnBuffer& bn_buffer, BufferMeta& meta) {
  QMMF_VERBOSE("%s: Enter camera_id(%u), imgcount(%u)",
      __func__, camera_id, imgcount);
  RecorderClientCallbacksAsync async_msg;
  async_msg.set_cmd(RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_SNAPSHOT_DATA);
  NotifySnapshotDataMsg *snapshot_msg = async_msg.mutable_snapshot_data();
  snapshot_msg->set_camera_id(camera_id);
  snapshot_msg->set_img_count(imgcount);
  BufferInfoMsg* buffer_info = snapshot_msg->mutable_buffer();

  {
    std::lock_guard<std::mutex> l(snapshot_buffers_lock_);
    if (snapshot_buffers_.count(bn_buffer.buffer_id) != 0) {
      buffer_info->set_ion_fd(-1);
      buffer_info->set_ion_meta_fd(-1);
    } else {
      buffer_info->set_ion_fd(bn_buffer.ion_fd);
      buffer_info->set_ion_meta_fd(bn_buffer.ion_meta_fd);
      snapshot_buffers_.emplace(bn_buffer.buffer_id);
    }
  }

  buffer_info->set_img_id(bn_buffer.img_id);
  buffer_info->set_size(bn_buffer.size);
  buffer_info->set_timestamp(bn_buffer.timestamp);
  buffer_info->set_seqnum(bn_buffer.seqnum);
  buffer_info->set_buffer_id(bn_buffer.buffer_id);
  buffer_info->set_flags(bn_buffer.flags);
  buffer_info->set_capacity(bn_buffer.capacity);

  BufferMetaMsg* meta_msg = snapshot_msg->mutable_meta();
  meta_msg->set_format(static_cast<BufferFormatMsg>(meta.format));
  meta_msg->set_n_planes(meta.n_planes);
  for (auto &&p_info : meta.planes) {
    PlaneInfoMsg* info = meta_msg->add_info();
    info->set_stride(p_info.stride);
    info->set_scanline(p_info.scanline);
    info->set_width(p_info.width);
    info->set_height(p_info.height);
    info->set_offset(p_info.offset);
    info->set_size(p_info.size);
  }

  SendCallbackData(async_msg);

  QMMF_VERBOSE("%s: Exit camera_id(%u), imgcount(%u)",
      __func__, camera_id, imgcount);
}

void RecorderServiceCallbackProxy::NotifyOfflineProcData(int32_t buf_fd,
                                                         uint32_t out_size) {
  QMMF_DEBUG("%s: Enter", __func__);

  RecorderClientCallbacksAsync async_msg;
  async_msg.set_cmd(
      RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_OFFLINE_CAMERA_DATA);

  NotifyOfflineCameraDataMsg *data = async_msg.mutable_offline_camera_data();

  data->set_buf_fd(buf_fd);
  data->set_encoded_size(out_size);

  SendCallbackData(async_msg);

  QMMF_DEBUG("%s: Exit", __func__);
}

void RecorderServiceCallbackProxy::NotifyVideoTrackData(uint32_t track_id,
                          std::vector<BnBuffer>& buffers,
                          std::vector<BufferMeta>& metas) {

  QMMF_VERBOSE("%s: Enter client_id(%u), track_id(%u)",
      __func__, client_id_, track_id);

  RecorderClientCallbacksAsync async_msg;
  async_msg.set_cmd(RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_VIDEO_TRACK_DATA);
  class NotifyVideoTrackDataMsg *nvt = async_msg.mutable_video_track_data();
  nvt->set_track_id(track_id);
  for (auto &&buffer : buffers) {
    QMMF_VERBOSE("%s: INPARAM: buffers[%s]", __func__,
                  buffer.ToString().c_str());
    BufferInfoMsg buffer_info;
    bool ismapped = false;
    {
      std::lock_guard<std::mutex> l(track_buffers_lock_);
      auto& buffer_ids = track_buffers_map_[track_id];

      // If ION fd has already been sent to client, no binder packing is
      // required, only index would be sufficient for client to get mapped
      // buffer from his own map.
      ismapped = (buffer_ids.count(buffer.buffer_id) != 0);

      QMMF_VERBOSE("%s: ion_fd=%d meta_fd=%d buffer_id=%d ismapped:%d",
          __func__, buffer.ion_fd, buffer.ion_meta_fd, buffer.buffer_id, ismapped);
    }

    if (ismapped) {
      buffer_info.set_ion_fd(-1);
      buffer_info.set_ion_meta_fd(-1);
    } else {
      buffer_info.set_ion_fd(buffer.ion_fd);
      buffer_info.set_ion_meta_fd(buffer.ion_meta_fd);

      {
        std::lock_guard<std::mutex> l(track_buffers_lock_);
        auto& buffer_ids = track_buffers_map_[track_id];
        buffer_ids.emplace(buffer.buffer_id);
      }

      QMMF_VERBOSE("%s: ion_fd=%d meta_fd=%d buffer_id=%d mapping:%d", __func__,
          buffer.ion_fd, buffer.ion_meta_fd, buffer.buffer_id, true);
    }

    buffer_info.set_img_id(buffer.img_id);
    buffer_info.set_size(buffer.size);
    buffer_info.set_timestamp(buffer.timestamp);
    buffer_info.set_seqnum(buffer.seqnum);
    buffer_info.set_buffer_id(buffer.buffer_id);
    buffer_info.set_flags(buffer.flags);
    buffer_info.set_capacity(buffer.capacity);

    *nvt->mutable_buffers()->Add() = buffer_info;
  }
  for (auto &&b_meta : metas) {
    BufferMetaMsg meta;
    meta.set_format(static_cast<BufferFormatMsg>(b_meta.format));
    meta.set_n_planes(b_meta.n_planes);
    for (auto &&p_info : b_meta.planes) {
      PlaneInfoMsg info;
      info.set_stride(p_info.stride);
      info.set_scanline(p_info.scanline);
      info.set_width(p_info.width);
      info.set_height(p_info.height);
      info.set_offset(p_info.offset);
      info.set_size(p_info.size);

      *meta.mutable_info()->Add() = info;
    }
    *nvt->mutable_metas()->Add() = meta;
  }

  SendCallbackData(async_msg);

  QMMF_VERBOSE("%s: Exit client_id(%u), track_id(%u)",
      __func__, client_id_, track_id);
}

void RecorderServiceCallbackProxy::NotifyVideoTrackEvent(uint32_t track_id,
                            EventType event_type,
                            void *event_data, size_t event_data_size) {

}

void RecorderServiceCallbackProxy::NotifyCameraResult(
    uint32_t camera_id, const CameraMetadata &result) {
  QMMF_VERBOSE("%s: Enter", __func__);

  RecorderClientCallbacksAsync async_msg;
  async_msg.set_cmd(RECORDER_SERVICE_CB_CMDS::RECORDER_NOTIFY_CAMERA_RESULT);
  auto ncr = async_msg.mutable_camera_result();
  ncr->set_camera_id(camera_id);
  const camera_metadata_t *meta_buffer = result.getAndLock();

  if (!meta_buffer) {
    const_cast<CameraMetadata &>(result).unlock(meta_buffer);
    return;
  }

  uint32_t size = CameraMetadata::get_camera_metadata_compact_size(meta_buffer);
  if (size <= 0) {
    const_cast<CameraMetadata &>(result).unlock(meta_buffer);
    return;
  }

  std::string data;
  data.resize(size);
  auto copy_ptr = CameraMetadata::copy_camera_metadata(&data.at(0), data.size(), meta_buffer);
  if (copy_ptr) {
    ncr->set_result_meta(data);
    const_cast<CameraMetadata &>(result).unlock(meta_buffer);
    SendCallbackData(async_msg);
  } else {
    const_cast<CameraMetadata &>(result).unlock(meta_buffer);
  }

  QMMF_VERBOSE("%s: Exit", __func__);
}

void RecorderServiceCallbackProxy::NotifyCancelCaptureImage() {
  QMMF_VERBOSE("%s: Enter", __func__);
  std::lock_guard<std::mutex> l(snapshot_buffers_lock_);
  snapshot_buffers_.clear();
  QMMF_VERBOSE("%s: Exit", __func__);
}

void RecorderServiceCallbackProxy::NotifyDeleteVideoTrack(uint32_t track_id) {
  QMMF_VERBOSE("%s: Enter", __func__);
  std::lock_guard<std::mutex> l(track_buffers_lock_);
  track_buffers_map_.erase(track_id);
  QMMF_VERBOSE("%s: Exit", __func__);
}
#endif // !HAVE_BINDER

}; //namespace recorder

}; //namespace qmmf
