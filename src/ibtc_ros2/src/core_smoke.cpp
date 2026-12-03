#include "include/ibtc.h"
#include <iostream>
// Tests the genuine upstream visual descriptor path, not place recognition.
int main() {
  cv::Mat image(360,640,CV_8UC1);
  cv::RNG random(42);random.fill(image,cv::RNG::UNIFORM,0,256);
  std::vector<cv::Point2f> corners{{100,100},{200,150},{300,200},{400,250}};
  cv::Mat integral(361,641,CV_32S,cv::Scalar(0));
  cv::Mat descriptors(100,64,CV_8U,cv::Scalar(0));
  std::vector<std::vector<__m128i>> brief;
  extract_brief_fromimage(corners,image,integral,descriptors,brief);
  if(brief.size()!=4){std::cerr<<"Unexpected descriptor count "<<brief.size()<<std::endl;return 1;}
  for(auto &b:brief)if(b.empty())return 2;
  std::cout<<"PASS: upstream iBTC image BRIEF extraction, count="<<brief.size()<<". This is not a localization accuracy test."<<std::endl;
  return 0;
}
