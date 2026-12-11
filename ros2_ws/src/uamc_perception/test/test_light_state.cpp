// Light state by brightness and hue in the housing crop plus the lamp's position (T8b, D5).
#include "gtest/gtest.h"
#include "opencv2/imgproc.hpp"

#include "light_state.hpp"

namespace uamc::observation
{
namespace
{

constexpr int kW = 24;
constexpr int kH = 96;  // a 1:4 housing, 32 px per lamp band

const cv::Scalar kRed(0, 0, 255);
const cv::Scalar kYellow(0, 255, 255);
const cv::Scalar kGreen(0, 255, 0);

cv::Mat housing(const cv::Scalar & body = cv::Scalar(18, 18, 18))
{
  return cv::Mat(kH, kW, CV_8UC3, body);
}

// Lamp `band` (0 top, 1 middle, 2 bottom) lit with `core`; a halo of `halo` around it.
void light(cv::Mat & image, int band, const cv::Scalar & core, const cv::Scalar & halo, int radius = 8)
{
  const cv::Point centre(kW / 2, 16 + 32 * band);
  cv::circle(image, centre, radius + 3, halo, cv::FILLED);
  cv::circle(image, centre, radius, core, cv::FILLED);
}

TEST(LightState, EachLitLampGivesItsColour)
{
  struct Case {int band; cv::Scalar colour; LightColour state;};
  for (const Case & c : {Case{0, kRed, LightColour::Red}, Case{1, kYellow, LightColour::Yellow},
      Case{2, kGreen, LightColour::Green}})
  {
    cv::Mat crop = housing();
    light(crop, c.band, c.colour, c.colour);
    const auto reading = read_light_state(crop);
    EXPECT_EQ(reading.state, c.state) << reading.reason;
    EXPECT_TRUE(reading.hue_seen);
    EXPECT_GT(reading.confidence, 0.7);
  }
}

TEST(LightState, AllLampsDarkIsUnknown)
{
  const auto reading = read_light_state(housing());
  EXPECT_EQ(reading.state, LightColour::Unknown);
  EXPECT_EQ(reading.confidence, 0.0);
  EXPECT_FALSE(reading.reason.empty());
}

TEST(LightState, TwoLitLampsAreAmbiguousSoUnknown)
{
  cv::Mat crop = housing();
  light(crop, 0, kRed, kRed);
  light(crop, 2, kGreen, kGreen);
  EXPECT_EQ(read_light_state(crop).state, LightColour::Unknown);
}

TEST(LightState, ALampWashedToWhiteWithAColouredHaloStillReadsByPosition)
{
  for (const int band : {0, 1, 2}) {
    cv::Mat crop = housing();
    const cv::Scalar halo = band == 0 ? kRed : band == 1 ? kYellow : kGreen;
    light(crop, band, cv::Scalar(255, 255, 255), halo, 5);
    const auto reading = read_light_state(crop);
    EXPECT_EQ(static_cast<int>(reading.state), band + 1) << reading.reason;
    EXPECT_TRUE(reading.hue_seen);
  }
}

TEST(LightState, ALampWashedCompletelyToWhiteReadsRedOrYellowByPositionWithLessConfidence)
{
  for (const int band : {0, 1}) {
    cv::Mat crop = housing();
    light(crop, band, cv::Scalar(255, 255, 255), cv::Scalar(255, 255, 255), 8);
    const auto washed = read_light_state(crop);
    EXPECT_EQ(static_cast<int>(washed.state), band + 1) << washed.reason;
    EXPECT_FALSE(washed.hue_seen);

    cv::Mat coloured = housing();
    light(coloured, band, band == 0 ? kRed : kYellow, band == 0 ? kRed : kYellow);
    EXPECT_LT(washed.confidence, read_light_state(coloured).confidence);
    EXPECT_GT(washed.confidence, 0.0);
  }
}

// M1 (stage B review): position alone must never say "go". A bright white patch in the bottom
// band (sunlit floor, glint) over a dim red lamp has no colour evidence for green.
TEST(LightState, AWhiteBottomBandWithADimRedLampIsNeverGreen)
{
  cv::Mat crop = housing();
  light(crop, 0, cv::Scalar(30, 30, 150), cv::Scalar(30, 30, 150));  // dim red, V 150
  light(crop, 2, cv::Scalar(255, 255, 255), cv::Scalar(255, 255, 255), 8);
  const auto reading = read_light_state(crop);
  EXPECT_NE(reading.state, LightColour::Green) << reading.reason;
  EXPECT_FALSE(reading.hue_seen);
}

TEST(LightState, AGreenLampWashedCompletelyToWhiteIsUnknownNotGreen)
{
  cv::Mat crop = housing();
  light(crop, 2, cv::Scalar(255, 255, 255), cv::Scalar(255, 255, 255), 8);
  const auto reading = read_light_state(crop);
  EXPECT_EQ(reading.state, LightColour::Unknown);
  EXPECT_EQ(reading.confidence, 0.0);
  EXPECT_NE(reading.reason.find("green"), std::string::npos) << reading.reason;
}

TEST(LightState, HueThatContradictsThePositionIsUnknown)
{
  cv::Mat crop = housing();
  light(crop, 0, kGreen, kGreen);  // a green lamp where the red one belongs: wrong crop or fault
  const auto reading = read_light_state(crop);
  EXPECT_EQ(reading.state, LightColour::Unknown);
  EXPECT_NE(reading.reason.find("disagree"), std::string::npos) << reading.reason;
}

TEST(LightState, DimLampBelowThePeakFloorIsUnknown)
{
  cv::Mat crop = housing();
  light(crop, 1, cv::Scalar(0, 60, 60), cv::Scalar(0, 60, 60));
  EXPECT_EQ(read_light_state(crop).state, LightColour::Unknown);
}

TEST(LightState, UniformlyBrightHousingHasNoLitLamp)
{
  // Sun on the housing: every band equally bright, nothing stands out.
  const auto reading = read_light_state(housing(cv::Scalar(200, 200, 200)));
  EXPECT_EQ(reading.state, LightColour::Unknown);
}

TEST(LightState, ACropTooSmallToReadIsUnknown)
{
  cv::Mat tiny(10, 4, CV_8UC3, cv::Scalar(0, 0, 255));
  const auto reading = read_light_state(tiny);
  EXPECT_EQ(reading.state, LightColour::Unknown);
  EXPECT_NE(reading.reason.find("small"), std::string::npos);
  EXPECT_EQ(read_light_state(cv::Mat()).state, LightColour::Unknown);
}

TEST(LightState, WorksOnASmallDistantHousing)
{
  // About 2 m away: a 9 x 36 px housing, lamps a few pixels across.
  cv::Mat crop(36, 9, CV_8UC3, cv::Scalar(18, 18, 18));
  cv::circle(crop, cv::Point(4, 6), 2, kRed, cv::FILLED);
  EXPECT_EQ(read_light_state(crop).state, LightColour::Red);
}

TEST(LightState, StateValuesMatchTheSignalStateMessage)
{
  EXPECT_EQ(static_cast<int>(LightColour::Unknown), 0);
  EXPECT_EQ(static_cast<int>(LightColour::Red), 1);
  EXPECT_EQ(static_cast<int>(LightColour::Yellow), 2);
  EXPECT_EQ(static_cast<int>(LightColour::Green), 3);
}

}  // namespace
}  // namespace uamc::observation
