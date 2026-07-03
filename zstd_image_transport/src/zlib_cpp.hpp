// Copyright (c) 2023, Open Source Robotics Foundation, Inc.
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

#ifndef ZLIB_CPP_HPP_
#define ZLIB_CPP_HPP_

#include <zlib.h>

#include <cstdint>
#include <vector>

#include <span>  // NOLINT(build/include_order) cpplint misclassifies <span>

namespace zlib
{

/// Compress processor (RAII wrapper over a z_stream).
class Comp
{
public:
  enum class Level : int
  {
    Default = -1,
    Min = 0,
    Level_1 = 1,
    Level_2 = 2,
    Level_3 = 3,
    Level_4 = 4,
    Level_5 = 5,
    Level_6 = 6,
    Level_7 = 7,
    Level_8 = 8,
    Max = 9
  };

  /// Construct a compressor.
  explicit Comp(Level level = Level::Default, bool zlib_header = false);

  /// Destructor, will release z_stream.
  ~Comp();

  Comp(const Comp &) = delete;
  Comp & operator=(const Comp &) = delete;

  /// Returns true if the compressor initialized successfully.
  [[nodiscard]] bool IsSucc() const noexcept {return init_ok_;}

  /// Compress `input`, returning the compressed bytes as one contiguous buffer.
  [[nodiscard]] std::vector<std::uint8_t> Process(
    std::span<const std::uint8_t> input, bool last_block = false);

private:
  z_stream zs_{};
  bool init_ok_ = false;
};

/// Decompress processor (RAII wrapper over a z_stream).
class Decomp
{
public:
  /// Construct a decompressor.
  Decomp();

  /// Destructor, will release z_stream.
  ~Decomp();

  Decomp(const Decomp &) = delete;
  Decomp & operator=(const Decomp &) = delete;

  /// Decompress `input`, returning the inflated bytes as one contiguous buffer.
  [[nodiscard]] std::vector<std::uint8_t> Process(std::span<const std::uint8_t> input);

private:
  z_stream zs_{};
  bool init_ok_ = false;
};

}  // namespace zlib

#endif  // ZLIB_CPP_HPP_
