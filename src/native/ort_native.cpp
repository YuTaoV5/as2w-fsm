#include <onnxruntime_cxx_api.h>
#include <memory>
#include <cstdio>
#include <vector>
#include <string>
#include <stdexcept>
namespace {
Ort::Env env(ORT_LOGGING_LEVEL_WARNING,"shadow");
struct Net {
 Ort::SessionOptions opts;
 Ort::Session session{nullptr};
 Ort::MemoryInfo cpu=Ort::MemoryInfo::CreateCpu(OrtArenaAllocator,OrtMemTypeDefault);
 std::vector<std::string> input;
 std::vector<std::vector<int64_t>> dims;
 std::vector<size_t> lengths;
 std::string output;
 size_t count=0;
 explicit Net(const char* path,const char *ins,const char* out,size_t width):output(out) {
  opts.SetInterOpNumThreads(1);
  opts.SetIntraOpNumThreads(1);
  session=Ort::Session(env,path,opts);
  Ort::AllocatorWithDefaultOptions a;
  std::string names;
  for(size_t i=0;i<session.GetInputCount();++i) {
   input.emplace_back(session.GetInputNameAllocated(i,a).get());
   names+=(i?",":"")+input.back();
   auto ti=session.GetInputTypeInfo(i);
   auto tensor=ti.GetTensorTypeAndShapeInfo();
   auto shape=tensor.GetShape();
   if(shape.empty() || shape[0]>1 || tensor.GetElementType()!=ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)throw std::runtime_error("input");
   shape[0]=1;
   size_t n=1;
   for(auto x:shape){if(x<1||x>4096)throw std::runtime_error("dim");n*=x;}
   dims.push_back(shape); lengths.push_back(n);count+=n;
  }
  if(names!=ins||count!=width)throw std::runtime_error("wrong input names or width");
 }
};
}
extern "C" void* load_net(const char* path,const char* ins,const char* out,size_t width){
 try{return new Net(path,ins,out,width);}
 catch(const std::exception& e){fprintf(stderr,"%s\n",e.what());return nullptr;}
}
extern "C" void free_net(Net* n){delete n;}
extern "C" int infer(Net* n,float *x,size_t len,float *y,size_t cap){
 try{
  if(!n||len!=n->count)return -1;
  std::vector<Ort::Value> inputs;
  std::vector<const char*> names;
  for(size_t i=0;i<n->input.size();++i){
   names.push_back(n->input[i].c_str());
   inputs.emplace_back(Ort::Value::CreateTensor<float>(n->cpu,x,n->lengths[i],n->dims[i].data(),n->dims[i].size()));
   x+=n->lengths[i];
  }
  const char* outputs[]={n->output.c_str()};
  auto z=n->session.Run(Ort::RunOptions{nullptr},names.data(),inputs.data(),inputs.size(),outputs,1);
  auto info=z[0].GetTensorTypeAndShapeInfo();
  if(info.GetElementType()!=ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT||info.GetElementCount()!=cap)return -2;
  auto p=z[0].GetTensorData<float>();
  std::copy(p,p+cap,y);return 0;
 }catch(const std::exception& e){fprintf(stderr,"%s\n",e.what());return -3;}
}
