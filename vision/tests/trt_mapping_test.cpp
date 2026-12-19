// 适配器单元测试：核对模型类别/颜色过滤和装甲板角点映射。
#include "infantry_adapter.hpp"
#include "detection.hpp"
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>
#define CHECK(expr) do { if(!(expr)) throw std::runtime_error("Failed: " #expr); } while(0)

static Detection sample(int id,int color=1,float score=.9f) {
  Detection d{};
  d.class_id=id;d.color=color;d.confidence=score;
  d.box={140,180,100,50};
  // Deliberately scrambled corners: TR,BR,TL,BL
  d.corners={cv::Point2f(240.f,180.f),cv::Point2f(240.f,230.f),
             cv::Point2f(140.f,180.f),cv::Point2f(140.f,230.f)};
  return d;
}
static void expectedCorners(const auto_aim::Armor& a) {
  CHECK(a.points.size()==4);
  CHECK(a.points[0]==cv::Point2f(140.f,180.f));
  CHECK(a.points[1]==cv::Point2f(240.f,180.f));
  CHECK(a.points[2]==cv::Point2f(240.f,230.f));
  CHECK(a.points[3]==cv::Point2f(140.f,230.f));
}
int main() {
  const auto all=YAML::Load("recognize_all: true\nmin_confidence: 0.25\n");
  InfantryAdapter any(all);
  CHECK(any.recognizeAll());
  const auto_aim::ArmorName name[12]={
    auto_aim::sentry,auto_aim::two,auto_aim::three,auto_aim::four,
    auto_aim::five,auto_aim::outpost,auto_aim::sentry,auto_aim::one,
    auto_aim::three,auto_aim::four,auto_aim::five,auto_aim::base};
  const auto_aim::Color color[4]={auto_aim::blue,auto_aim::red,
                                   auto_aim::extinguish,auto_aim::purple};
  for(int id=0;id<12;++id) {
    for(int c=0;c<4;++c) {
      const auto d=sample(id,c);
      CHECK(any.accepts(d));
      const auto a=any.convert({d},{1280,960});
      CHECK(a.size()==1);
      CHECK(a.front().name==name[id]);
      CHECK(a.front().type==(id<6?auto_aim::small:auto_aim::big));
      CHECK(a.front().color==color[c]);
      CHECK(a.front().class_id==id);
      expectedCorners(a.front());
    }
  }
  CHECK(!any.accepts(sample(-1)));
  CHECK(!any.accepts(sample(12)));
  CHECK(!any.accepts(sample(2,4)));
  CHECK(!any.accepts(sample(2,1,.1f)));
  CHECK(!any.accepts(sample(2,1,std::numeric_limits<float>::quiet_NaN())));

  InfantryAdapter filtered(YAML::Load(
    "recognize_all: false\nenemy_color: red\ninfantry_numbers: [3, 5]\nmin_confidence: 0.25\n"));
  CHECK(!filtered.recognizeAll());
  for(int id=0;id<12;++id) {
    const bool wanted=(id==2 || id==4 || id==8 || id==10);
    CHECK(filtered.accepts(sample(id,1))==wanted);
    CHECK(!filtered.accepts(sample(id,0)));
    CHECK(!filtered.accepts(sample(id,2)));
    CHECK(!filtered.accepts(sample(id,3)));
  }
  CHECK(filtered.convert({sample(2,1),sample(3,1),sample(10,1)}, {1280,960}).size()==2);
  InfantryAdapter blue(YAML::Load(
    "recognize_all: false\nenemy_color: blue\ninfantry_numbers: [4]\nmin_confidence: .25\n"));
  CHECK(blue.accepts(sample(3,0)));
  CHECK(blue.accepts(sample(9,0)));
  CHECK(!blue.accepts(sample(3,1)));
  CHECK(!blue.accepts(sample(2,0)));
  CHECK(blue.convert({sample(3,0)}, {1280,960}).front().color==auto_aim::blue);
  // Backwards compatibility: old YAML without recognize_all is still filtered.
  InfantryAdapter legacy(YAML::Load("enemy_color: red\ninfantry_numbers: [3]\n"));
  CHECK(!legacy.recognizeAll());
  CHECK(legacy.accepts(sample(2,1)));
  CHECK(!legacy.accepts(sample(4,1)));

  std::vector<float> output(30*18,0.f);
  auto* d=output.data();
  d[0]=80.f;d[1]=170.f;d[2]=120.f;d[3]=190.f;
  d[4]=.9f;d[5]=2.f;d[6]=.1f;d[7]=.9f;
  d[10]=80.25f;d[11]=170.5f;d[12]=119.9f;d[13]=170.5f;
  d[14]=119.9f;d[15]=189.5f;d[16]=80.25f;d[17]=189.5f;
  Letterbox lb{};lb.scale=.5f;lb.left=0;lb.top=80;
  float max_score=0;
  auto decoded=decodeDetections(output,lb,cv::Size(1280,960),.25f,max_score);
  CHECK(decoded.size()==1);
  CHECK(std::abs(decoded[0].corners[0].x-160.5f)<.001f);
  CHECK(std::abs(decoded[0].corners[0].y-181.f)<.001f);
  CHECK(filtered.convert(decoded,cv::Size(1280,960)).size()==1);
  CHECK(any.convert(decoded,cv::Size(1280,960)).size()==1);
  std::cout<<"PASS: all 12 model classes x 4 colors; selective red/blue + numbers;"
           <<" PnP corners; letterbox; invalid IDs and scores\n";
}
