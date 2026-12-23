// Copyright (c) 2023
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include "compressed_depth_image_transport/rvl_codec.hpp"
#include <gtest/gtest.h>

#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "compressed_depth_image_transport/codec.hpp"

TEST(RvlCodecTest, reciprocalTestEmpty) {
  const int size = 1000000;
  std::vector<uint16_t> original(size);
  std::vector<unsigned char> compressed(3 * size + 4);
  std::vector<uint16_t> decompressed(size);
  compressed_depth_image_transport::RvlCodec rvl;

  // Constant depth.
  const int validDepth = 42;
  std::fill(original.begin(), original.end(), validDepth);
  int compressedSize = rvl.CompressRVL(&original[0], &compressed[0], size);
  EXPECT_GT(compressedSize, 0);
  EXPECT_TRUE(rvl.DecompressRVL(
      &compressed[0], &decompressed[0], size, compressedSize));
  EXPECT_TRUE(std::equal(original.begin(), original.end(), decompressed.begin()));

  // Totally invalid depth.
  const int invalidDepth = 0;
  std::fill(original.begin(), original.end(), invalidDepth);
  compressedSize = rvl.CompressRVL(&original[0], &compressed[0], size);
  EXPECT_GT(compressedSize, 0);
  EXPECT_TRUE(rvl.DecompressRVL(
      &compressed[0], &decompressed[0], size, compressedSize));
  EXPECT_TRUE(std::equal(original.begin(), original.end(), decompressed.begin()));

  // Empty depth.
  EXPECT_EQ(rvl.CompressRVL(NULL, NULL, 0), 0);
  rvl.DecompressRVL(NULL, NULL, 0);  // should not die.
  EXPECT_TRUE(rvl.DecompressRVL(NULL, NULL, 0, 0));
}

TEST(RvlCodecTest, reciprocalTestRandom) {
  const int size = 1000000;
  std::vector<uint16_t> original(size);
  std::vector<unsigned char> compressed(3 * size + 4);
  std::vector<uint16_t> decompressed(size);
  compressed_depth_image_transport::RvlCodec rvl;

  // Populate depths with random size of runs with random values.
  for (int i = 0; i < size; ) {
    int length = std::min<int>(rand() % 10, size - i);  // NOLINT
    int value = rand() % 10;  // NOLINT
    std::fill(&original[i], &original[i] + length, value);
    i += length;
  }

  const int compressedSize =
    rvl.CompressRVL(&original[0], &compressed[0], size);
  EXPECT_GT(compressedSize, 0);
  EXPECT_LT(compressedSize, compressed.size());
  EXPECT_TRUE(rvl.DecompressRVL(
      &compressed[0], &decompressed[0], size, compressedSize));
  EXPECT_TRUE(std::equal(original.begin(), original.end(), decompressed.begin()));
}

TEST(RvlCodecTest, rejectsMalformedInput) {
  compressed_depth_image_transport::RvlCodec rvl;
  std::vector<uint16_t> output(4, 0);

  // VLE run of 140 zeros cannot fit in a 4-pixel output buffer.
  const std::vector<unsigned char> oversized_zeros = {0x00, 0x00, 0x20, 0xc9};
  EXPECT_FALSE(rvl.DecompressRVL(
      oversized_zeros.data(), output.data(), 4, oversized_zeros.size()));

  // Four zero bytes decode empty runs and would read a word past the end.
  const std::vector<unsigned char> truncated = {0, 0, 0, 0};
  EXPECT_FALSE(rvl.DecompressRVL(
      truncated.data(), output.data(), 4, truncated.size()));

  EXPECT_TRUE(rvl.DecompressRVL(nullptr, nullptr, 0, 0));
}

TEST(RvlCodecTest, allZeroImageRoundTrip) {
  const int rows = 480;
  const int cols = 640;
  const int size = rows * cols;
  std::vector<uint16_t> original(size, 0);
  std::vector<unsigned char> compressed(3 * size + 12);
  std::vector<uint16_t> decompressed(size, 1);
  compressed_depth_image_transport::RvlCodec rvl;

  const int compressedSize =
    rvl.CompressRVL(&original[0], &compressed[0], size);
  ASSERT_GT(compressedSize, 0);
  EXPECT_LE(compressedSize, 16);
  ASSERT_TRUE(rvl.ValidateRVL(&compressed[0], size, compressedSize));
  ASSERT_TRUE(rvl.DecompressRVL(
      &compressed[0], &decompressed[0], size, compressedSize));
  EXPECT_TRUE(std::equal(original.begin(), original.end(), decompressed.begin()));
}

TEST(RvlCodecTest, validateRejectsMalformedInput) {
  compressed_depth_image_transport::RvlCodec rvl;
  const std::vector<unsigned char> oversized_zeros = {0x00, 0x00, 0x20, 0xc9};
  EXPECT_FALSE(rvl.ValidateRVL(oversized_zeros.data(), 4, oversized_zeros.size()));

  const std::vector<unsigned char> truncated = {0, 0, 0, 0};
  EXPECT_FALSE(rvl.ValidateRVL(truncated.data(), 4, truncated.size()));

  EXPECT_FALSE(rvl.ValidateRVL(nullptr, 4, 0));
  EXPECT_TRUE(rvl.ValidateRVL(nullptr, 0, 0));
  EXPECT_FALSE(rvl.DecompressRVL(oversized_zeros.data(), nullptr, 4, oversized_zeros.size()));
}

TEST(RvlCodecTest, legacyDecompressRVL) {
  const int size = 4096;
  std::vector<uint16_t> original(size, 0);
  std::vector<unsigned char> compressed(3 * size + 4);
  std::vector<uint16_t> decompressed(size, 1);
  compressed_depth_image_transport::RvlCodec rvl;

  const int compressedSize =
    rvl.CompressRVL(&original[0], &compressed[0], size);
  ASSERT_GT(compressedSize, 0);
  rvl.DecompressRVL(&compressed[0], &decompressed[0], size);
  EXPECT_TRUE(std::equal(original.begin(), original.end(), decompressed.begin()));
}

// The decoder rejects RVL images with more pixels than max_rvl_pixels, even when
// the payload is tiny and valid (an all-zero image compresses to a few bytes).
TEST(RvlCodecTest, decodeHonorsMaxPixels) {
  sensor_msgs::msg::Image image;
  image.width = 64;
  image.height = 64;
  image.encoding = sensor_msgs::image_encodings::TYPE_16UC1;
  image.step = image.width * 2;
  image.data.assign(image.step * image.height, 0);

  auto compressed = compressed_depth_image_transport::encodeCompressedDepthImage(image, "rvl");
  ASSERT_TRUE(compressed);

  const uint64_t num_pixels = static_cast<uint64_t>(image.width) * image.height;
  auto decoded = compressed_depth_image_transport::decodeCompressedDepthImage(
    *compressed, num_pixels);
  ASSERT_TRUE(decoded);
  EXPECT_EQ(decoded->width, image.width);
  EXPECT_EQ(decoded->height, image.height);
  EXPECT_EQ(decoded->data, image.data);

  EXPECT_FALSE(
    compressed_depth_image_transport::decodeCompressedDepthImage(*compressed, num_pixels - 1));

  // The default limit accepts ordinary camera resolutions.
  EXPECT_TRUE(compressed_depth_image_transport::decodeCompressedDepthImage(*compressed));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
