#pragma once
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>
namespace Hmi::Ui {
struct Rect { uint16_t x1 = 0, y1 = 0, x2 = 0, y2 = 0; }; // half-open pixel area
enum class Key : uint8_t { Key0, Key1, Key2, Key3, Key4, Key5, None };
enum class KeyEventType : uint8_t { ShortPress, LongPress, Press, None };
struct InputEvent { Key key = Key::None; KeyEventType type = KeyEventType::None; uint32_t duration_ms = 0; };
enum class FixState : uint8_t { NoFix, Fix2D, Fix3D };
enum class OrientationMode : uint8_t { HeadingUp, NorthUp };
struct Settings { uint8_t brightness_percent = 100; bool auto_dim = false; OrientationMode orientation = OrientationMode::HeadingUp; };
struct TrackPoint { double latitude = 0.0; double longitude = 0.0; };
struct Model {
  float speed_kph = 0.0f; float heading_deg = 0.0f; float altitude_m = 0.0f; float temperature_c = 0.0f;
  bool gnss_valid = false; bool position_valid = false; bool heading_valid = false; bool clock_valid = false; bool altitude_valid = false;
  FixState fix = FixState::NoFix; uint8_t hour = 0; uint8_t minute = 0;
  bool timer_paused = false; bool ride_valid = false; bool moving = false;
  double trip_km = 0.0; double odometer_km = 0.0; uint32_t elapsed_seconds = 0;
  Settings settings; std::vector<TrackPoint> track;
};
enum class CommandType : uint8_t { None, CycleBrightness, SetBrightness, ToggleAutoDim, ToggleOrientation, ToggleTimer, ResetTimer };
struct Command { CommandType type = CommandType::None; uint8_t brightness_percent = 0; };
struct MapOverlayRequest { uint16_t width_px=0; uint16_t height_px=0; double latitude=0.0; double longitude=0.0; bool position_valid=false; bool heading_up=false; float heading_deg=0.0f; };
struct MapOverlay { uint8_t state=0; uint16_t width_px=0; uint16_t height_px=0; std::vector<uint8_t> pixels; bool heading_up = false; }; // state 0 empty, 1 ready 1bpp rows
class Platform {
public:
  virtual ~Platform() = default;
  virtual bool present(const Rect& area, const uint16_t* rgb565_pixels) = 0;
  virtual void* allocateBuffer(size_t bytes) = 0;
  virtual void freeBuffer(void* ptr) = 0;
  virtual MapOverlay fetchMapOverlay(const MapOverlayRequest& request) = 0;
};
class View {
public:
  virtual ~View() = default;
  virtual bool initialize(Platform& platform, uint16_t width, uint16_t height) = 0;
  virtual void update(const Model& model) = 0;
  virtual std::optional<Command> handleInput(const InputEvent& event) = 0;
  virtual void shutdown() = 0;
};
}
