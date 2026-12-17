/*
 * PnmFileTest.cpp
 *
 * Regression test for https://github.com/ANYbotics/grid_map/issues/561:
 * pnmfile.hpp must compile when included, and the PGM, PPM and VLIB
 * readers and writers must round-trip image data.
 */

#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "grid_map_sdf/distance_transform/pnmfile.hpp"

using distance_transform::image;
using distance_transform::rgb;
using distance_transform::uchar;

namespace
{

std::string tempFile(const std::string & name)
{
  return ::testing::TempDir() + "grid_map_sdf_pnmfile_test_" + name;
}

}  // namespace

TEST(PnmFile, PgmRoundTrip)
{
  image<uchar> original(4, 3);
  for (int y = 0; y < original.height(); ++y) {
    for (int x = 0; x < original.width(); ++x) {
      imRef((&original), x, y) = static_cast<uchar>(20 * y + x);
    }
  }

  const std::string file = tempFile("image.pgm");
  distance_transform::savePGM(&original, file.c_str());
  std::unique_ptr<image<uchar>> loaded(distance_transform::loadPGM(file.c_str()));

  ASSERT_EQ(loaded->width(), original.width());
  ASSERT_EQ(loaded->height(), original.height());
  for (int y = 0; y < original.height(); ++y) {
    for (int x = 0; x < original.width(); ++x) {
      EXPECT_EQ(imRef(loaded, x, y), imRef((&original), x, y));
    }
  }
}

TEST(PnmFile, PpmRoundTrip)
{
  image<rgb> original(3, 2);
  for (int y = 0; y < original.height(); ++y) {
    for (int x = 0; x < original.width(); ++x) {
      const uchar value = static_cast<uchar>(10 * y + x);
      imRef((&original), x, y) = rgb{value, static_cast<uchar>(value + 1),
        static_cast<uchar>(value + 2)};
    }
  }

  const std::string file = tempFile("image.ppm");
  distance_transform::savePPM(&original, file.c_str());
  std::unique_ptr<image<rgb>> loaded(distance_transform::loadPPM(file.c_str()));

  ASSERT_EQ(loaded->width(), original.width());
  ASSERT_EQ(loaded->height(), original.height());
  for (int y = 0; y < original.height(); ++y) {
    for (int x = 0; x < original.width(); ++x) {
      EXPECT_TRUE(imRef(loaded, x, y) == imRef((&original), x, y));
    }
  }
}

TEST(PnmFile, VlibRoundTrip)
{
  image<float> original(2, 2);
  imRef((&original), 0, 0) = 0.5F;
  imRef((&original), 1, 0) = -1.25F;
  imRef((&original), 0, 1) = 3.0F;
  imRef((&original), 1, 1) = 1e6F;

  const std::string file = tempFile("image.vlib");
  distance_transform::save_image(&original, file.c_str());
  image<float> * raw = nullptr;
  distance_transform::load_image(&raw, file.c_str());
  std::unique_ptr<image<float>> loaded(raw);

  ASSERT_EQ(loaded->width(), original.width());
  ASSERT_EQ(loaded->height(), original.height());
  for (int y = 0; y < original.height(); ++y) {
    for (int x = 0; x < original.width(); ++x) {
      EXPECT_EQ(imRef(loaded, x, y), imRef((&original), x, y));
    }
  }
}
