// Copyright 2019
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

#ifndef COMPRESSED_DEPTH_IMAGE_TRANSPORT__RVL_CODEC_HPP_
#define COMPRESSED_DEPTH_IMAGE_TRANSPORT__RVL_CODEC_HPP_

#include <cstddef>
#include <cstdint>

namespace compressed_depth_image_transport
{

/// Run-length and Variable-Length encoding (RVL) of 16-bit depth images.
/**
 * See A. D. Wilson, "Fast Lossless Depth Image Compression", 2017.
 */
class RvlCodec {
public:
  RvlCodec();
  /// Compress input data into output.
  /**
   * The size of output can be equal to (1.5 * numPixels + 4) in the worst case.
   *
   * \param input The 16-bit depth values
   * \param output Buffer for the compressed data
   * \param numPixels Number of values in input
   * \return The size of the compressed data, in bytes
   */
  int CompressRVL(
    const uint16_t * input, unsigned char * output,
    int numPixels);
  /// Decompress input data into output.
  /**
   * \param input The compressed data
   * \param output Buffer for the 16-bit depth values, of numPixels elements
   * \param numPixels Number of values to decompress
   * \param inputSize Number of bytes available in input
   * \return true on success, false if input is truncated or malformed
   */
  bool DecompressRVL(
    const unsigned char * input, uint16_t * output,
    int numPixels, size_t inputSize);

  bool ValidateRVL(
    const unsigned char * input, int numPixels, size_t inputSize);

  /// Compatibility overload without input bounds checking.
  void DecompressRVL(
    const unsigned char * input, uint16_t * output,
    int numPixels);

private:
  RvlCodec(const RvlCodec &);
  RvlCodec & operator=(const RvlCodec &);

  void EncodeVLE(int value);
  int DecodeVLE();
  bool DecodeRVL(
    const unsigned char * input, uint16_t * output,
    int numPixels, size_t inputSize, bool unboundedInput);

  int *buffer_;
  int *pBuffer_;
  int word_;
  int nibblesWritten_;
  size_t inputWordsRemaining_;
  bool unboundedInput_;
  bool inputError_;
};

}  // namespace compressed_depth_image_transport

#endif  // COMPRESSED_DEPTH_IMAGE_TRANSPORT__RVL_CODEC_HPP_
