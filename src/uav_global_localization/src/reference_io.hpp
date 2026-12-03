#pragma once
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <array>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>

namespace btc_adapter {
inline std::string sha256(const std::filesystem::path &path) {
  std::ifstream input(path,std::ios::binary);
  if(!input)throw std::runtime_error("Cannot hash reference: "+path.string());
  std::unique_ptr<EVP_MD_CTX,decltype(&EVP_MD_CTX_free)> ctx(EVP_MD_CTX_new(),EVP_MD_CTX_free);
  if(!ctx||EVP_DigestInit_ex(ctx.get(),EVP_sha256(),nullptr)!=1)throw std::runtime_error("SHA256 initialization failed");
  std::array<char,65536> block{};
  while(input){input.read(block.data(),block.size());if(EVP_DigestUpdate(ctx.get(),block.data(),input.gcount())!=1)throw std::runtime_error("SHA256 update failed");}
  if(!input.eof())throw std::runtime_error("Reference read failed");
  std::array<unsigned char,EVP_MAX_MD_SIZE> digest{};unsigned length=0;
  if(EVP_DigestFinal_ex(ctx.get(),digest.data(),&length)!=1)throw std::runtime_error("SHA256 finalization failed");
  std::ostringstream result;result<<std::hex<<std::setfill('0');
  for(unsigned i=0;i<length;++i)result<<std::setw(2)<<unsigned(digest[i]);
  return result.str();
}
inline std::filesystem::path inside(const std::filesystem::path &root,const std::string &relative) {
  const std::filesystem::path name(relative);
  if(name.empty()||name.is_absolute())throw std::runtime_error("Invalid reference path");
  for(const auto &part:name)if(part=="..")throw std::runtime_error("Reference path escapes directory");
  const auto base=std::filesystem::canonical(root),path=std::filesystem::canonical(base/name);
  auto a=base.begin(),b=path.begin();
  for(;a!=base.end()&&b!=path.end();++a,++b)if(*a!=*b)throw std::runtime_error("Reference symlink escapes directory");
  if(a!=base.end())throw std::runtime_error("Reference path escapes directory");
  return path;
}
inline Eigen::Matrix4d rigid(const nlohmann::json &value) {
  if(value.size()!=4)throw std::runtime_error("Invalid reference pose dimensions");
  Eigen::Matrix4d pose;
  for(int r=0;r<4;++r){if(value.at(r).size()!=4)throw std::runtime_error("Invalid reference pose row");
    for(int c=0;c<4;++c)pose(r,c)=value.at(r).at(c).get<double>();}
  const Eigen::Matrix3d rotation=pose.block<3,3>(0,0);
  if(!pose.allFinite()||(pose.row(3)-Eigen::RowVector4d(0,0,0,1)).norm()>1e-6||
     (rotation.transpose()*rotation-Eigen::Matrix3d::Identity()).norm()>1e-4||std::abs(rotation.determinant()-1)>1e-4)
    throw std::runtime_error("Invalid rigid reference pose");
  return pose;
}
}
