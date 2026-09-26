/**
BSD 3-Clause License

This file is part of the Basalt project.
https://gitlab.com/VladyslavUsenko/basalt.git

Copyright (c) 2019, Vladyslav Usenko and Nikolaus Demmel.
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>

#include <Eigen/Geometry>

#include <basalt/utils/vio_config.h>

#include <basalt/io/dataset_io.h>
#include <basalt/calibration/calibration.hpp>
#include <basalt/camera/stereographic_param.hpp>
#include <basalt/utils/sophus_utils.hpp>

#include <tbb/concurrent_queue.h>

namespace basalt {

using KeypointId = size_t;

struct OpticalFlowInput {
  using Ptr = std::shared_ptr<OpticalFlowInput>;

  int64_t t_ns;
  std::vector<ImageData> img_data;
};

struct OpticalFlowResult {
  using Ptr = std::shared_ptr<OpticalFlowResult>;

  int64_t t_ns;
  std::vector<Eigen::aligned_map<KeypointId, Eigen::AffineCompact2f>>
      observations;

  std::vector<std::map<KeypointId, size_t>> pyramid_levels;

  OpticalFlowInput::Ptr input_images;
};

class OpticalFlowBase {
 public:
  using Ptr = std::shared_ptr<OpticalFlowBase>;

  using OutputQueue = tbb::concurrent_bounded_queue<OpticalFlowResult::Ptr>;

  virtual ~OpticalFlowBase() = default;

  tbb::concurrent_bounded_queue<OpticalFlowInput::Ptr> input_queue;

  /// @brief Attach or detach the consumer queue for tracked frames.
  ///
  /// WHY: the consumer queue lives inside the VIO estimator, which is destroyed
  /// and rebuilt on every reset while the optical-flow thread keeps running. A
  /// bare pointer let that thread test the pointer and then push through it
  /// after the estimator had already gone. Passing nullptr here returns only
  /// once any in-flight push has returned, so the caller may then destroy the
  /// queue safely.
  ///
  /// @param queue Consumer queue, or nullptr to detach.
  void setOutputQueue(OutputQueue* queue) {
    std::lock_guard<std::mutex> lock(output_queue_mutex_);
    output_queue_ = queue;
  }

  /// @brief Hand a result to the consumer queue, if one is attached.
  ///
  /// The push is non-blocking so the lock is never held across a wait: a
  /// blocking push into a full queue would stall this thread with the lock
  /// held and deadlock setOutputQueue(nullptr) during teardown. A full queue
  /// means the estimator is behind, so the frame is dropped rather than
  /// buffered.
  ///
  /// @param[in] result   Result to hand over.
  /// @param[in] retry_ms  Upper bound in milliseconds on how long to keep
  ///                      retrying a full queue; 0 means try exactly once and
  ///                      never sleep.
  /// @return true if the consumer took the result, false if no consumer is
  ///         attached or the queue stayed full for the whole retry budget.
  /// @post   droppedOutputCount() has grown by one if this returned false
  ///         while a consumer was attached.
  bool pushOutput(const OpticalFlowResult::Ptr& result, int retry_ms = 0) {
    for (int attempt = 0; attempt <= retry_ms; ++attempt) {
      {
        std::lock_guard<std::mutex> lock(output_queue_mutex_);
        if (output_queue_ == nullptr) return false;
        if (output_queue_->try_push(result)) return true;
      }
      // The sleep belongs between attempts, not after the last one: with the
      // default retry_ms of 0 this is the hot path and must not block.
      if (attempt == retry_ms) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    dropped_output_count_.fetch_add(1, std::memory_order_relaxed);
    return false;
  }

  /// @brief Number of results dropped because the consumer queue stayed full.
  ///
  /// A silent drop degrades the estimate exactly when the machine is already
  /// overloaded, so the node publishes this alongside the keypoint statistics.
  uint64_t droppedOutputCount() const {
    return dropped_output_count_.load(std::memory_order_relaxed);
  }

  Eigen::MatrixXf patch_coord;

 protected:
  /// Milliseconds pushOutput() keeps retrying a full consumer queue when it is
  /// handing over the shutdown terminator, which must not be dropped.
  static constexpr int kTerminatorRetryMs = 100;

 private:
  mutable std::mutex output_queue_mutex_;
  OutputQueue* output_queue_ = nullptr;
  std::atomic<uint64_t> dropped_output_count_{0};
};

class OpticalFlowFactory {
 public:
  static OpticalFlowBase::Ptr getOpticalFlow(const VioConfig& config,
                                             const Calibration<double>& cam);
};
}  // namespace basalt
