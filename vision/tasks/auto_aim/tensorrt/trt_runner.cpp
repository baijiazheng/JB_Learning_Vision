// TensorRT推理引擎：加载FP16模型，执行CUDA预处理与推理，回传结果。
#include "trt_runner.hpp"
#include "cuda_utils.hpp"
#include "gpu_letterbox.hpp"
#include <cuda_fp16.h>
#include <algorithm>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace {
size_t countElements(const nvinfer1::Dims& dims) {
    size_t result = 1;
    for (int i=0; i<dims.nbDims; ++i) {
        if (dims.d[i] <= 0) throw std::runtime_error("Unresolved tensor dimension");
        result *= static_cast<size_t>(dims.d[i]);
    }
    return result;
}
std::string shape(const nvinfer1::Dims& d) {
    std::ostringstream s; s << '[';
    for (int i=0;i<d.nbDims;++i) { if(i) s << ','; s << d.d[i]; }
    s << ']'; return s.str();
}
size_t dtypeBytes(nvinfer1::DataType t) {
    if (t == nvinfer1::DataType::kFLOAT) return 4;
    if (t == nvinfer1::DataType::kHALF) return 2;
    throw std::runtime_error("FP16/FP32 engine I/O required");
}
}
void TensorRT::Logger::log(Severity s, const char* msg) noexcept {
    if (s <= Severity::kWARNING) std::cerr << "[TRT] " << msg << '\n';
}
TensorRT::TensorRT(const std::string& path, bool profile_gpu, bool zero_copy_raw)
    : profile_gpu_(profile_gpu), zero_copy_raw_(zero_copy_raw) {
    std::ifstream f(path,std::ios::binary|std::ios::ate);
    if (!f) throw std::runtime_error("Cannot open TensorRT engine: " + path);
    const auto length = f.tellg();
    if (length <= 0) throw std::runtime_error("Engine is empty");
    f.seekg(0); std::vector<char> serialized(static_cast<size_t>(length));
    f.read(serialized.data(),static_cast<std::streamsize>(length));
    if (!f) throw std::runtime_error("Cannot read engine");
    runtime_.reset(nvinfer1::createInferRuntime(logger_));
    if (!runtime_) throw std::runtime_error("createInferRuntime failed");
    engine_.reset(runtime_->deserializeCudaEngine(serialized.data(),serialized.size()));
    if (!engine_) throw std::runtime_error("Incompatible engine: build FP16 engine on this Jetson");
    context_.reset(engine_->createExecutionContext());
    if (!context_) throw std::runtime_error("createExecutionContext failed");
    if (engine_->getNbIOTensors() != 2) throw std::runtime_error("Expected one input and one output tensor");
    for (int i=0; i<engine_->getNbIOTensors(); ++i) {
        std::string name=engine_->getIOTensorName(i);
        if (engine_->getTensorIOMode(name.c_str())==nvinfer1::TensorIOMode::kINPUT) input_name_=name;
        else output_name_=name;
    }
    if (input_name_.empty() || output_name_.empty()) throw std::runtime_error("Bad I/O tensor names");
    auto in_dims = engine_->getTensorShape(input_name_.c_str());
    if (in_dims.nbDims!=4) throw std::runtime_error("Input must be 4D");
    if (in_dims.d[0]==-1) in_dims.d[0]=1;
    if (in_dims.d[0]!=1 || in_dims.d[1]!=3 || in_dims.d[2]!=640 || in_dims.d[3]!=640)
        throw std::runtime_error("Expected input [1,3,640,640], got " + shape(in_dims));
    if (!context_->setInputShape(input_name_.c_str(),in_dims)) throw std::runtime_error("setInputShape failed");
    auto out_dims=context_->getTensorShape(output_name_.c_str());
    if (out_dims.nbDims!=3 || out_dims.d[0]!=1 || out_dims.d[1]!=30 || out_dims.d[2]!=18)
        throw std::runtime_error("Expected output [1,30,18], got " + shape(out_dims));
    input_dtype_=engine_->getTensorDataType(input_name_.c_str());
    output_dtype_=engine_->getTensorDataType(output_name_.c_str());
    input_elements_=countElements(in_dims); output_elements_=countElements(out_dims);
    input_bytes_=input_elements_*dtypeBytes(input_dtype_);
    output_bytes_=output_elements_*dtypeBytes(output_dtype_);
    decoded_.resize(output_elements_);
    CUDA_CHECK(cudaStreamCreateWithFlags(&stream_,cudaStreamNonBlocking));
    for (auto& e: events_) CUDA_CHECK(cudaEventCreateWithFlags(&e,cudaEventDefault));
    CUDA_CHECK(cudaMalloc(&device_input_,input_bytes_));
    CUDA_CHECK(cudaMalloc(&device_output_,output_bytes_));
    // Pinned output allows the D2H transfer to be asynchronous on this stream.
    CUDA_CHECK(cudaHostAlloc(&pinned_output_,output_bytes_,cudaHostAllocDefault));
    if (!context_->setTensorAddress(input_name_.c_str(),device_input_) ||
        !context_->setTensorAddress(output_name_.c_str(),device_output_))
        throw std::runtime_error("setTensorAddress failed");
    std::cout << "[TRT] input=" << shape(in_dims) << " dtype=" << (input_bytes_/input_elements_*8)
              << "bit output=" << shape(out_dims) << " dtype=" << (output_bytes_/output_elements_*8)
              << "bit | GPU profile=" << profile_gpu_ << '\n';
}
TensorRT::~TensorRT() {
    if (stream_) cudaStreamSynchronize(stream_);
    if (graph_exec_) cudaGraphExecDestroy(graph_exec_);
    if (device_src_) cudaFree(device_src_);
    if (pinned_src_) cudaFreeHost(pinned_src_);
    if (pinned_output_) cudaFreeHost(pinned_output_);
    if (device_input_) cudaFree(device_input_);
    if (device_output_) cudaFree(device_output_);
    for (auto& e: events_) if(e) cudaEventDestroy(e);
    if(stream_) cudaStreamDestroy(stream_);
}
void TensorRT::ensureSource(size_t bytes) {
    if (bytes <= src_capacity_) return;
    // The previous frame is synchronized before the source storage can be reused.
    if (device_src_) { CUDA_CHECK(cudaFree(device_src_)); device_src_=nullptr; }
    if (pinned_src_) { CUDA_CHECK(cudaFreeHost(pinned_src_)); pinned_src_=nullptr; mapped_src_=nullptr; }
    CUDA_CHECK(cudaHostAlloc(&pinned_src_,bytes,zero_copy_raw_?cudaHostAllocMapped:cudaHostAllocDefault));
    if (zero_copy_raw_) CUDA_CHECK(cudaHostGetDevicePointer(&mapped_src_,pinned_src_,0));
    CUDA_CHECK(cudaMalloc(&device_src_,bytes));
    src_capacity_=bytes;
}
void TensorRT::enableCudaGraph() {
    CUDA_CHECK(cudaMemsetAsync(device_input_,0,input_bytes_,stream_));
    if (!context_->enqueueV3(stream_)) { std::cerr << "[GRAPH] warmup failed, normal enqueue\n"; return; }
    CUDA_CHECK(cudaStreamSynchronize(stream_));
    cudaGraph_t graph = nullptr;
    cudaError_t err = cudaStreamBeginCapture(stream_,cudaStreamCaptureModeGlobal);
    if (err!=cudaSuccess) {
        std::cerr << "[GRAPH] capture start failed: " << cudaGetErrorString(err) << '\n';
        cudaGetLastError(); return;
    }
    const bool ok = context_->enqueueV3(stream_);
    err = cudaStreamEndCapture(stream_,&graph);
    if (!ok || err!=cudaSuccess || !graph) {
        std::cerr << "[GRAPH] unsupported, standard enqueueV3 used\n";
        if(graph) cudaGraphDestroy(graph);
        cudaGetLastError(); return;
    }
    // CUDA 12.6 supports the three-argument overload (flags) here.
    err=cudaGraphInstantiate(&graph_exec_,graph,0ULL);
    cudaGraphDestroy(graph);
    if (err!=cudaSuccess) {
        std::cerr << "[GRAPH] instantiate failed: " << cudaGetErrorString(err) << '\n';
        graph_exec_=nullptr; cudaGetLastError(); return;
    }
    std::cout << "[GRAPH] enabled (TensorRT only)\n";
}
const std::vector<float>& TensorRT::execute(GpuTimings& t, bool has_upload, bool has_preprocess) {
    if (graph_exec_) CUDA_CHECK(cudaGraphLaunch(graph_exec_,stream_));
    else if (!context_->enqueueV3(stream_)) throw std::runtime_error("TensorRT enqueueV3 failed");
    CUDA_CHECK(cudaEventRecord(events_[3],stream_));
    CUDA_CHECK(cudaMemcpyAsync(pinned_output_,device_output_,output_bytes_,cudaMemcpyDeviceToHost,stream_));
    if (profile_gpu_) CUDA_CHECK(cudaEventRecord(events_[4],stream_));
    // Detection NMS output is CPU decoded, so one wait per frame remains necessary.
    CUDA_CHECK(cudaStreamSynchronize(stream_));
    CUDA_CHECK(cudaEventElapsedTime(&t.infer_ms,events_[2],events_[3]));
    if (profile_gpu_) {
        if (has_upload) CUDA_CHECK(cudaEventElapsedTime(&t.h2d_ms,events_[0],events_[1]));
        if (has_preprocess) CUDA_CHECK(cudaEventElapsedTime(&t.preprocess_ms,events_[1],events_[2]));
        CUDA_CHECK(cudaEventElapsedTime(&t.d2h_ms,events_[3],events_[4]));
    }
    if (output_dtype_ == nvinfer1::DataType::kFLOAT) {
        std::memcpy(decoded_.data(),pinned_output_,output_bytes_);
    } else {
        const auto* half = static_cast<const __half*>(pinned_output_);
        for (size_t i=0;i<output_elements_;++i) decoded_[i]=__half2float(half[i]);
    }
    return decoded_;
}
const std::vector<float>& TensorRT::runCpu(const void* input, size_t elements, GpuTimings& t) {
    t={};
    if (!input || elements!=input_elements_) throw std::runtime_error("Bad input size");
    if(profile_gpu_)CUDA_CHECK(cudaEventRecord(events_[0],stream_));
    CUDA_CHECK(cudaMemcpyAsync(device_input_,input,input_bytes_,cudaMemcpyHostToDevice,stream_));
    if(profile_gpu_)CUDA_CHECK(cudaEventRecord(events_[1],stream_));
    CUDA_CHECK(cudaEventRecord(events_[2],stream_));
    return execute(t,true,false);
}
const std::vector<float>& TensorRT::runGpu(const CameraFrame& frame, bool model_bgr, GpuTimings& t,
                                          bool allow_bayer_2x) {
    t={};
    const bool is_raw = !frame.bayer.empty();
    const cv::Mat& pixels=is_raw?frame.bayer:frame.bgr;
    if (pixels.empty() || (is_raw?pixels.type()!=CV_8UC1:pixels.type()!=CV_8UC3))
        throw std::runtime_error("Expected Bayer8/BGR8 frame");
    if (is_raw && frame.pattern==BayerPattern::NONE)
        throw std::runtime_error("Unrecognized Bayer format");
    const size_t row_bytes=size_t(pixels.cols)*pixels.elemSize();
    const size_t bytes=row_bytes*size_t(pixels.rows);
    ensureSource(bytes);
    if (pixels.isContinuous()) std::memcpy(pinned_src_,pixels.data,bytes);
    else for (int y=0; y<pixels.rows; ++y)
        std::memcpy(static_cast<unsigned char*>(pinned_src_)+size_t(y)*row_bytes,
                    pixels.ptr(y),row_bytes);
    const bool use_map = is_raw && zero_copy_raw_;
    if(profile_gpu_) CUDA_CHECK(cudaEventRecord(events_[0],stream_));
    const uint8_t* gpu_src=nullptr;
    if (use_map) gpu_src=static_cast<const uint8_t*>(mapped_src_);
    else {
        CUDA_CHECK(cudaMemcpyAsync(device_src_,pinned_src_,bytes,cudaMemcpyHostToDevice,stream_));
        gpu_src=static_cast<const uint8_t*>(device_src_);
    }
    if(profile_gpu_) CUDA_CHECK(cudaEventRecord(events_[1],stream_));
    const auto lb=letterboxFor(frame.size());
    const bool half = input_dtype_==nvinfer1::DataType::kHALF;
    if (is_raw)
        launch_letterbox_bayer(gpu_src,pixels.cols,pixels.rows,static_cast<int>(row_bytes),
                               lb.new_width,lb.new_height,lb.left,lb.top,
                               static_cast<int>(frame.pattern),model_bgr,half,device_input_,stream_,allow_bayer_2x);
    else
        launch_letterbox_bgr(gpu_src,pixels.cols,pixels.rows,static_cast<int>(row_bytes),
                             lb.new_width,lb.new_height,lb.left,lb.top,
                             model_bgr,half,device_input_,stream_);
    CUDA_CHECK(cudaGetLastError());
    CUDA_CHECK(cudaEventRecord(events_[2],stream_));
    return execute(t,true,true);
}
