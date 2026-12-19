#pragma once

// Image-domain processing: tone mapping (a value range onto a 256-entry
// palette), mirroring, scaling and output pixel format. The CPU path here has
// no ESPHome or ESP-IDF dependency and is unit-tested on a host; the P4's PPA
// backend lives in isp.cpp.
//
// Tone mapping happens once at input resolution (into an 8-bit index image);
// scaling then works on indices, so cost per output pixel is a few integer
// operations and a palette lookup. The interpolating scalers take the mapped
// values with 8 more bits of fraction and round to a palette entry per output
// pixel: where neighbouring pixels are less than a palette entry apart (a
// scene much narrower than the range), the steps between entries then follow
// the scene's contours, not the input's pixel grid.
//
// Tone mapping is linear over the range by default. Two options change it:
// - equalize mixes in histogram equalization (with a plateau limit and
//   smoothed over frames), giving more colours to the temperatures the scene
//   actually contains;
// - detail amplifies local differences against a smoothed copy of the frame
//   (base/detail separation), which sharpens edges and small features.

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "../video_core/frame.h"

namespace esphome {
namespace isp {

enum class Upscale : uint8_t { NEAREST = 0, BILINEAR = 1, BICUBIC = 2 };
// Clockwise, applied after mirroring.
enum class Rotation : uint8_t { R0 = 0, R90 = 1, R180 = 2, R270 = 3 };

struct Rgb {
  uint8_t r, g, b;
};

struct Options {
  float range_min{15.0f};  // input value mapped to palette index 0
  float range_max{40.0f};  // input value mapped to palette index 255
  bool mirror_x{false};
  bool mirror_y{false};
  // Rotation is not done by the stages below (tone mapping, scaling, spots,
  // map_point): a frame to be rotated is first turned with orient(), and
  // those stages then see it unrotated and unmirrored.
  Rotation rotate{Rotation::R0};
  uint8_t scale{1};  // output = input * scale, 1..20
  Upscale upscale{Upscale::NEAREST};
  video::ImageFormat format{video::ImageFormat::RGB565_LE};
  float equalize{0.0f};  // 0 = linear .. 1 = fully histogram-equalized
  float detail{0.0f};    // detail gain; 0 = off
  // How much of a frame's equalization curve replaces the previous one
  // (0..1; 1: at once). Smoothing keeps the colours from flickering.
  float curve_blend{0.25f};
};

// The curve_blend for a frame that came `interval_ms` after the previous one:
// the curve follows the scene with a time constant of 150 ms, whatever the
// frame rate (a quarter per frame at 25 frames/s, all of it at 1 frame/s).
float curve_blend_for(uint32_t interval_ms);

// Whether tone mapping is the plain linear map (no equalization, no detail).
inline bool linear_tone(const Options &o) { return !(o.equalize > 0.0f) && !(o.detail > 0.0f); }

// Maps an input pixel's centre to output pixel coordinates under `o`
// (mirroring and scaling), for overlays.
struct Point {
  int x, y;
};

// Orientation: mirroring (x then y, as Options) and then a clockwise rotation.
// The size of a w x h frame after `r`.
inline bool rotation_swaps(Rotation r) { return r == Rotation::R90 || r == Rotation::R270; }
// Writes `in` (w x h) mirrored and rotated into `out`, which holds w * h
// values and is h x w when the rotation swaps the sides, else w x h.
void orient(const float *in, uint16_t w, uint16_t h, bool mirror_x, bool mirror_y, Rotation r, float *out);
// Where input pixel coordinates (x, y) (a w x h frame; pixel centres at whole
// numbers) land in the oriented frame.
void orient_point(float x, float y, uint16_t w, uint16_t h, bool mirror_x, bool mirror_y, Rotation r, float *ox,
                  float *oy);
// The largest whole scale (1..20) at which a w x h frame fits within
// fit_w x fit_h; 1 when it is already larger.
uint8_t fit_scale(uint16_t w, uint16_t h, uint16_t fit_w, uint16_t fit_h);
Point map_point(const Options &o, uint16_t in_w, uint16_t in_h, float x, float y);

// Spot meters: points placed on the output image as it is shown (after
// mirroring), in fractions of its width and height from the top left (0..1).
static constexpr uint8_t MAX_SPOTS = 8;
static constexpr uint8_t SPOT_HIDDEN_BIT = 0x80;
static constexpr uint8_t SPOT_COLOR_MASK = 0x7F;
struct Spot {
  float x{0.5f}, y{0.5f};
  uint8_t material{0};  // index into MATERIALS
  // Low 7 bits: 0..MAX_SPOTS-1 colour index. Bit 7 (SPOT_HIDDEN_BIT): omit from video overlay.
  uint8_t color{0};
};
inline bool spot_hidden(const Spot &s) { return (s.color & SPOT_HIDDEN_BIT) != 0; }
inline uint8_t spot_color(const Spot &s) { return static_cast<uint8_t>(s.color & SPOT_COLOR_MASK); }

// Surfaces a spot can be set to, with their emissivity (long-wave infrared,
// typical values; a real surface varies with finish and angle). The first,
// "default", has none: the spot shows the temperature as the source computed
// it.
struct Material {
  const char *key;
  const char *label;
  float emissivity;
};
extern const Material MATERIALS[];
extern const uint8_t MATERIAL_COUNT;
// The index of the material with this key or label (any case); 0 (default)
// when there is none.
uint8_t material_index(const std::string &name);

// A temperature t (degrees C) that a source computed for emissivity e_source
// with reflected temperature reflected, re-corrected for a surface of
// emissivity e (grey body: radiance in proportion to the fourth power of the
// absolute temperature). t unchanged when either emissivity or the reflected
// temperature is unknown.
float correct_emissivity(float t, float e_source, float e, float reflected);

// The spot list as text for a text sensor: "x,y,material,color[,primary[,reference]];..."
// with x and y in percent (one decimal), the material's key, the colour index,
// optional ",1" on the primary spot, and optional ",0,1" / ",1,1" on the reference spot.
std::string format_spots(const Spot *spots, uint8_t count, uint8_t primary_spot = 0, uint8_t reference_spot = 0);
// How close to a spot a toggle removes it, as a fraction of the image
// height: about the reach of an overlay's reticle (28 px of 480).
static constexpr float SPOT_HIT_RADIUS = 0.06f;
// Removes the spot nearest (fx, fy) if it is within SPOT_HIT_RADIUS, else adds
// a spot of `material` there (when fewer than MAX_SPOTS) with the lowest
// colour no other spot has. `aspect` is the image's width over its height.
// If `removed_index` is non-null, it is set to the 0-based index removed, or -1.
// Returns whether the list changed.
bool toggle_spot(Spot *spots, uint8_t &count, float fx, float fy, float aspect, uint8_t material,
                 int *removed_index = nullptr);
// The lowest colour none of `spots` has (MAX_SPOTS when all are taken).
uint8_t free_spot_color(const Spot *spots, uint8_t count);
// The output pixel at (fx, fy) of an out_w x out_h image.
Point spot_point(uint16_t out_w, uint16_t out_h, float fx, float fy);
// The input value shown at (fx, fy) of the output image under `o`: the input
// interpolated bilinearly between the four nearest pixel centres, as the
// image is upscaled.
float spot_value(const float *in, uint16_t in_w, uint16_t in_h, const Options &o, float fx, float fy);

// Polygon exclusion zone in normalized output-image coordinates (0..1).
static constexpr uint8_t MAX_EXCLUDE_ZONES = 4;
static constexpr uint8_t MAX_EXCLUDE_VERTS = 8;
struct ExcludePoly {
  float x[MAX_EXCLUDE_VERTS]{};
  float y[MAX_EXCLUDE_VERTS]{};
  uint8_t count{0};
};
bool point_in_poly(float x, float y, const ExcludePoly &p);
// Mean input value over output-image box [x1, x2] x [y1, y2] (0..1), excluding
// any pixels inside `excludes[0..exclude_count)`. Returns NAN if no valid pixels remain.
float region_value(const float *in, uint16_t in_w, uint16_t in_h, const Options &o, float x1, float y1, float x2,
                   float y2, const ExcludePoly *excludes = nullptr, uint8_t exclude_count = 0);

class CpuIsp {
 public:
  void set_palette(const std::array<Rgb, 256> &palette);
  const std::array<Rgb, 256> &palette() const { return this->palette_; }

  // Tone-maps `in` (in_w x in_h values) to the index image (mirroring applied).
  // False when the index buffer cannot be allocated. Equalization keeps its
  // curve between calls, so frames of one stream should go through one CpuIsp.
  bool tone_map(const float *in, uint16_t in_w, uint16_t in_h, const Options &o);
  const uint8_t *indices() const { return this->idx_.data(); }

  // Writes the tone-mapped image at indices() to `dst` (stride bytes per
  // row), scaled by o.scale, in o.format.
  void render(const Options &o, uint8_t *dst, uint32_t stride) const;

  // Colours an index image (w x h, w bytes per row), such as a hardware
  // scaler's output from indices(), into `dst` (stride bytes per row) in
  // `format`.
  void lookup(const uint8_t *idx, uint16_t w, uint16_t h, video::ImageFormat format, uint8_t *dst,
              uint32_t stride) const;

  // Unscaled output in one pass: tone-maps `in` (mirroring applied) straight
  // to `dst` in o.format, as tone_map() then render() would at scale 1,
  // without the index image.
  void map_direct(const float *in, uint16_t in_w, uint16_t in_h, const Options &o, uint8_t *dst,
                  uint32_t stride) const;

  uint16_t width() const { return this->w_; }
  uint16_t height() const { return this->h_; }

 protected:
  void write_px_(uint8_t *p, uint8_t idx, video::ImageFormat f) const;
  template<video::ImageFormat F> void bilinear_(const uint16_t *src, int s, uint8_t *dst, uint32_t stride) const;
  template<video::ImageFormat F> void bicubic_(const uint16_t *src, int s, uint8_t *dst, uint32_t stride) const;
  // The tone curve at CURVE_BINS + 1 evenly spaced points over the range.
  void update_curve_(const float *in, size_t n, const Options &o);
  template<video::ImageFormat F>
  void lookup_(const uint8_t *idx, uint16_t w, uint16_t h, uint8_t *dst, uint32_t stride) const;
  template<video::ImageFormat F>
  void map_direct_(const float *in, uint16_t in_w, uint16_t in_h, const Options &o, uint8_t *dst,
                   uint32_t stride) const;
  std::array<Rgb, 256> palette_{};
  std::array<uint16_t, 256> pal565_le_{};  // palette as RGB565 values
  video::LargeBuffer<uint8_t> idx_;
  // The same image before rounding: index * FINE_ONE, 0 .. 255 * FINE_ONE.
  // Filled by tone_map() when its options ask for an interpolating scaler.
  static constexpr int FINE_ONE = 256;
  video::LargeBuffer<uint16_t> fine_;
  bool fine_valid_{false};
  uint16_t w_{0}, h_{0};

 public:
  static constexpr int CURVE_BINS = 64;

 protected:
  std::array<float, CURVE_BINS + 1> curve_{};
  bool curve_valid_{false};
  float curve_lo_{0}, curve_hi_{0};
  video::LargeBuffer<float> base_;  // the smoothed frame, for detail
};

}  // namespace isp
}  // namespace esphome
