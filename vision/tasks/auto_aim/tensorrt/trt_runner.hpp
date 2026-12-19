// TensorRT运行器接口：声明引擎推理和GPU计时结构。
#pragma once
#include "frames.hpp"
#include "preprocess.hpp"
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <cuda_fp16.h>
#include <memory>
#include <string>
#include <vector>

struct GpuTimings {
    float infer_ms = 0.f;
    float h2d_ms = 0.f;
    float preprocess_ms = 0.f;
    float d2h_ms = 0.f;
};

class TensorRT {
public:
    explicit TensorRT(const std::string& engine_path, bool profile_gpu, bool zero_copy_raw);
    ~TensorRT();
    TensorRT(const TensorRT&) = delete;
    TensorRT& operator=(const TensorRT&) = delete;
    nvinfer1::DataType inputType() const { return input_dtype_; }
    void enableCudaGraph();
    // CPU input is already 640x640 CHW in the engine's exact I/O type.
    const std::vector<float>& runCpu(const void* input, size_t elements, GpuTimings& timings);
    // GPU-fused preprocessing. --gpu-bayer inputs raw Bayer8, otherwise BGR8.
    const std::vector<float>& runGpu(const CameraFrame& frame, bool model_bgr, GpuTimings& timings,
                                     bool allow_bayer_2x = false);
private:
    struct Logger final : nvinfer1::ILogger {
        void log(Severity severity, const char* msg) noexcept override;
    } logger_;
    std::unique_ptr<nvinfer1::IRuntime> runtime_;
    std::unique_ptr<nvinfer1::ICudaEngine> engine_;
    std::unique_ptr<nvinfer1::IExecutionContext> context_;
    std::string input_name_, output_name_;
    nvinfer1::DataType input_dtype_ = nvinfer1::DataType::kFLOAT;
    nvinfer1::DataType output_dtype_ = nvinfer1::DataType::kFLOAT;
    size_t input_elements_ = 0, output_elements_ = 0;
    size_t input_bytes_ = 0, output_bytes_ = 0;
    cudaStream_t stream_ = nullptr;
    cudaEvent_t events_[5]{}; // upload start/end, preprocess end, TRT end, D2H end
    cudaGraphExec_t graph_exec_ = nullptr;
    void* device_input_ = nullptr;
    void* device_output_ = nullptr;
    void* device_src_ = nullptr;
    void* pinned_src_ = nullptr;
    void* mapped_src_ = nullptr;
    void* pinned_output_ = nullptr;
    size_t src_capacity_ = 0;
    bool profile_gpu_ = false, zero_copy_raw_ = false;
    std::vector<float> decoded_;
    void ensureSource(size_t nbytes);
    const std::vector<float>& execute(GpuTimings& timings, bool has_upload, bool has_preprocess);
};
