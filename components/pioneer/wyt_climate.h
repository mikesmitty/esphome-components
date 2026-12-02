#pragma once

#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/hal.h"
#include "esphome/components/climate/climate.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/switch/switch.h"
#include "esphome/core/preferences.h"

#ifdef USE_REMOTE_TRANSMITTER
#include "wyt_remote.h"
#include "esphome/components/remote_base/remote_base.h"
#include "esphome/components/remote_base/pioneer_wyt_protocol.h"
#endif

namespace esphome {
namespace pioneer {
namespace wyt {

static const uint8_t WYT_QUERY_COMMAND[8] = {0xBB, 0x00, 0x01, 0x04, 0x02, 0x01, 0x00, 0xBD};

static const uint8_t WYT_HEADER_SIZE = 5;
static const uint8_t WYT_QUERY_COMMAND_SIZE = 8;
static const uint8_t WYT_QUERY_RESPONSE_SIZE = 61;
static const uint8_t WYT_STATE_COMMAND_SIZE = 35;
// Consecutive polls where the unit disagrees with the commanded settings before local state is resynced from the unit
static const uint8_t WYT_RESYNC_MISMATCH_POLLS = 2;
// Silence between IR frames, as the factory remote leaves; the unit rejects frames that run together
static const uint32_t WYT_IR_FRAME_GAP_MS = 70;
// How long to wait for the unit to answer a query or command before giving up on the reply. It normally starts
// answering ~200 ms after the request.
static const uint32_t WYT_REPLY_TIMEOUT_MS = 1000;
// Follow me counts as active until the last reading is this old. While it is, the reading is sent again after any
// command, since a setpoint change over UART took the unit out of follow me each time it was tried, and
// follow_me_sensor is reported as the current temperature.
static const uint32_t WYT_FOLLOW_ME_MAX_AGE_MS = 10 * 60 * 1000;
// Room compensation: the setpoint range the unit takes, the furthest the offset may go either way, how far past the
// halfway point between two half degrees the computed setpoint has to get before an update moves the unit to the
// other one, and how old a room reading can be and still be used
static const float WYT_SETPOINT_MIN_C = 16.0f;
static const float WYT_SETPOINT_MAX_C = 31.0f;
static const float WYT_ROOM_OFFSET_LIMIT_C = 8.0f;
static const float WYT_ROOM_SETPOINT_HYSTERESIS_C = 0.1f;
static const uint32_t WYT_ROOM_TEMP_MAX_AGE_MS = 20 * 60 * 1000;
// Mixed into the climate's preference hash for the room compensation preferences
static const uint32_t WYT_ROOM_PREF_KEY = 0x524F4F4D;

// The learned room compensation offsets, as saved
struct RoomOffsets {
  float heat;
  float cool;
};

// Which request the unit is still answering
enum class PendingReply : uint8_t {
  None,
  Query,
  Command,
};

enum class Source : uint8_t {
  Controller = 0x00,
  Appliance = 0x01,
};

enum class Dest : uint8_t {
  Controller = 0x00,
  Appliance = 0x01,
};

enum class Command : uint8_t {
  Set = 0x03,
  Get = 0x04,
};

enum class Mode : uint8_t {
  Cool = 0x01,
  Fan = 0x02,
  Dry = 0x03,
  Heat = 0x04,
  Auto = 0x05,
};

enum class CmdMode : uint8_t {
  Off = 0x00,
  Heat = 0x01,
  Dry = 0x02,
  Cool = 0x03,
  Fan = 0x07,
  Auto = 0x08,
};

enum class FanSpeed : uint8_t {
  Auto = 0x00,
  Low = 0x01,
  MediumLow = 0x04,
  Medium = 0x02,
  MediumHigh = 0x05,
  High = 0x03,
};

enum class CmdFanSpeed : uint8_t {
  Auto = 0x00,
  Low = 0x02,
  MediumLow = 0x06,
  Medium = 0x03,
  MediumHigh = 0x07,
  High = 0x05,
};

enum class SleepMode : uint8_t {
  Off = 0x00,
  Standard = 0x01,
  Elderly = 0x02,
  Child = 0x03,
};

enum class VerticalFlow : uint8_t {
  Off = 0x00,
  On = 0x07,
};

enum class UpDownFlow : uint8_t {
  Auto = 0x00,
  TopFix = 0x01,
  UpperFix = 0x02,
  MiddleFix = 0x03,
  LowerFix = 0x04,
  BottomFix = 0x05,
  UpDownFlow = 0x08,
  UpFlow = 0x10,
  DownFlow = 0x18,
};

enum class LeftRightFlow : uint8_t {
  Auto = 0x00,
  LeftFix = 0x01,
  MiddleLeftFix = 0x02,
  MiddleFix = 0x03,
  MiddleRightFix = 0x04,
  RightFix = 0x05,
  LeftRightFlow = 0x08,
  LeftFlow = 0x10,
  MiddleFlow = 0x18,
  RightFlow = 0x20,
};

enum class OutdoorStatus : uint8_t {
  Idle = 0x00,
  Running = 0x0a,
};

/** All commands sent to the WYT MCU begin with this header */
union Header {
  struct {
    // 00
    uint8_t magic;
    // 01
    Source source;
    // 02
    Dest dest;
    // 03
    Command command;
    // 04
    uint8_t length;
  } __attribute__((packed));
  uint8_t bytes[WYT_HEADER_SIZE];
};

/** A request to update the MCU state to the one in this object. */
typedef union {
  struct {
    // 00..04
    Header header;
    // 05..06
    uint8_t unknown1[2];
    // 07
    uint8_t unknown2 : 2;
    bool power : 1;
    bool unknown3 : 2;
    bool beeper : 1;
    bool display : 1;
    bool eco : 1;
    // 08
    CmdMode mode : 4;
    bool health : 1;  // FIXME: Verify
    bool unknown4 : 1;
    bool turbo : 1;
    bool mute : 1;
    // 09
    uint8_t setpoint_whole;
    // 10
    CmdFanSpeed fan_speed : 3;
    VerticalFlow vertical_flow : 3;
    bool unknown5 : 1;
    bool freeze_protection : 1;
    // 11
    uint8_t unknown6 : 2;
    bool setpoint_half_digit : 1;
    bool horizontal_flow : 1;
    uint8_t unknown7 : 4;
    // uint8_t unknown8 : 2;
    // 12..17
    uint8_t unknown9[6];
    // 18 Reduced output for use with a generator (0: 100%, 1: 30%, 2: 50%, 3: 80%)
    uint8_t gen_mode : 2;
    uint8_t unknown10 : 6;
    // 19
    SleepMode sleep;
    // 20..31
    uint8_t unknown11[12];
    // 32
    UpDownFlow up_down_flow;
    // 33
    LeftRightFlow left_right_flow;
    // 34
    uint8_t checksum;
  } __attribute__((packed));
  uint8_t bytes[WYT_STATE_COMMAND_SIZE];
} SetCommand;

/** Holds a response from the WYT MCU describing its current operating state. */
typedef union {
  struct {
    // 00
    uint8_t magic;
    // 01
    Source source;
    // 02
    Dest dest;
    // 03
    Command command;
    // 04
    uint8_t command_length;
    // 05..06
    uint8_t unknown1[2];
    // 07
    Mode mode : 3;
    bool unknown2 : 1;
    bool power : 1;
    bool display : 1;
    bool eco : 1;
    bool turbo : 1;
    // 08
    uint8_t setpoint_whole : 4;
    FanSpeed fan_speed : 3;
    bool unknown3 : 1;
    // 09
    bool setpoint_half_digit : 1;
    bool unknown4 : 1;
    bool health : 1;
    uint8_t unknown5 : 3;
    bool timer_enabled : 1;
    uint8_t unknown6 : 1;
    // 10
    uint8_t unknown7 : 5;
    bool horizontal_flow : 1;
    bool vertical_flow : 1;
    bool unknown8 : 1;
    // 11
    uint8_t timer_hours_remaining;
    // 12
    uint8_t timer_minutes_remaining;
    // 13..16
    uint8_t unknown9[4];
    // 17 Indoor temperature in 0.4°C counts, offset by 50. The unit reports whole °C, so odd degrees land on a half
    // count, which goes in indoor_temp_half
    uint8_t indoor_temp_base;
    // 18
    uint8_t unknown10 : 3;
    bool indoor_temp_half : 1;
    uint8_t unknown10b : 4;
    // 19
    SleepMode sleep : 2;
    uint8_t unknown11 : 5;
    bool four_way_valve_on : 1;
    // 20..29
    uint8_t unknown12[10];
    // 30
    uint8_t indoor_heat_exchanger_temp;
    // 31
    uint8_t unknown13;
    // 32
    uint8_t unknown14 : 7;
    bool freeze_protection : 1;
    // 33
    uint8_t unknown15 : 7;
    bool mute : 1;
    // 34
    uint8_t indoor_fan_speed;
    // 35
    uint8_t outdoor_temp;
    // 36
    uint8_t condenser_coil_temp;
    // 37
    uint8_t compressor_discharge_temp;
    // 38
    uint8_t compressor_frequency;
    // 39
    uint8_t outdoor_fan_speed;
    // 40
    OutdoorStatus outdoor_unit_status : 4;
    uint8_t unknown16 : 2;
    bool heat_mode : 1;
    bool unknown17 : 1;
    // 41..44
    uint8_t unknown18[4];
    // 45
    uint8_t supply_voltage;
    // 46
    uint8_t current_used_amps;
    // 47
    uint8_t gen_mode;
    // 48..50
    uint8_t unknown19[3];
    // 51
    UpDownFlow up_down_flow;
    // 52
    LeftRightFlow left_right_flow;
    // 53..60
    uint8_t unknown20[8];
  } __attribute__((packed));
  uint8_t bytes[WYT_QUERY_RESPONSE_SIZE];
} StateResponse;

class WytClimate : public climate::Climate, public PollingComponent, public uart::UARTDevice {
 public:
  void setup() override;
  void dump_config() override;
  void update() override;
  void loop() override;

  void set_defrost_binary_sensor(binary_sensor::BinarySensor *sensor) { this->defrost_binary_sensor_ = sensor; }
  void set_indoor_fan_speed_sensor(sensor::Sensor *sensor) { this->indoor_fan_speed_sensor_ = sensor; }
  void set_outdoor_fan_speed_sensor(sensor::Sensor *sensor) { this->outdoor_fan_speed_sensor_ = sensor; }
  void set_outdoor_temperature_sensor(sensor::Sensor *sensor) { this->outdoor_sensor_ = sensor; }
  void set_power_sensor(sensor::Sensor *sensor) { this->power_sensor_ = sensor; }
  void set_indoor_temperature_sensor(sensor::Sensor *sensor) { this->indoor_sensor_ = sensor; }
  void set_follow_me_sensor(sensor::Sensor *sensor) { this->follow_me_sensor_ = sensor; }
#ifdef USE_REMOTE_TRANSMITTER
  void set_transmitter(remote_base::RemoteTransmitterBase *transmitter) { this->transmitter_ = transmitter; }
#endif

  // Room compensation: regulate on a room sensor by steering the unit's setpoint, see the README
  void set_room_compensation_sensor(sensor::Sensor *sensor) { this->room_sensor_ = sensor; }
  void set_room_compensation_update_interval(uint32_t interval_ms) { this->room_update_interval_ms_ = interval_ms; }
  void set_room_compensation_kp(float kp) { this->room_kp_ = kp; }
  // Per hour
  void set_room_compensation_ki(float ki) { this->room_ki_ = ki; }
  void set_room_compensation_deadband(float deadband) { this->room_deadband_ = deadband; }
  void set_room_compensation_initial_offsets(float heat, float cool) {
    this->heat_offset_ = heat;
    this->cool_offset_ = cool;
  }
  void set_room_compensation_switch(switch_::Switch *sw) { this->room_switch_ = sw; }
  void set_room_compensation_offset_sensor(sensor::Sensor *sensor) { this->room_offset_sensor_ = sensor; }
  // Turn room compensation on or off. Called by its switch.
  void set_room_compensation_enabled(bool enabled);

  // Send commands based on updated climate settings
  void refresh();
  void validate_target_temperature();

  bool is_busy() const { return this->busy_ > 0; }
  bool is_defrosting() const { return (this->state_.mode == Mode::Heat && !this->state_.heat_mode); }
  climate::ClimateAction get_action();
  optional<std::string> get_pioneer_custom_fan_mode();
  optional<climate::ClimateFanMode> get_pioneer_fan_mode();
  climate::ClimateMode get_mode();
  climate::ClimateSwingMode get_swing_mode();
  float get_setpoint();
  float get_temperature();

  int get_indoor_fan_speed() const { return static_cast<int>(this->state_.indoor_fan_speed); }
  int get_outdoor_fan_speed() const { return static_cast<int>(this->state_.outdoor_fan_speed); }
  int get_outdoor_temperature() const { return static_cast<int>(this->state_.outdoor_temp) - 20; }
  int get_power_usage() const { return this->state_.supply_voltage * this->state_.current_used_amps; }

  /* ############### */
  /* ### ACTIONS ### */
  /* ############### */

  void do_remote_temp(float temp_c, bool beeper = false);
  void do_follow_me_off(bool beeper = false);
  void do_display_toggle() {
    this->set_display(!this->enable_display_);
    this->refresh();
  }
  void do_beeper_on() {
    this->set_beeper(true);
    this->refresh();
  }
  void do_beeper_off() {
    this->set_beeper(false);
    this->refresh();
  }

#ifdef USE_REMOTE_TRANSMITTER
  // Get an IR command to override the internal temperature sensor with a remote sensor reading that better represents
  // the room temperature. Referred to in the manual as "I Feel" or "Follow Me" mode.
  // This command is generated based on the current state to avoid inadvertent settings changes.
  IrFanCommand get_fan_command_from_state();
  IrGeneralCommand get_general_command_from_state();
#endif

  void set_beeper(bool enable_beeper) { this->enable_beeper_ = enable_beeper; }
  void set_display(bool enable_display) { this->enable_display_ = enable_display; }

 protected:
  // The current state of the climate device
  uint8_t raw_state_[WYT_QUERY_RESPONSE_SIZE];
  StateResponse state_;
  bool enable_beeper_{false};
  bool enable_display_{true};

  uint8_t busy_{0};
  uint8_t command_delay_{2};
  uint8_t mismatch_polls_{0};

  // The unit takes longer than the UART read timeout to answer, so update() sends the query and loop() reads the
  // reply once it has arrived. Nothing else is written until the reply is in or WYT_REPLY_TIMEOUT_MS has passed,
  // since a command sent while the unit was still answering a query has been seen to go ignored.
  PendingReply awaiting_reply_{PendingReply::None};
  uint32_t request_sent_ms_{0};
  // A command waiting for the unit to finish answering, sent from loop()
  bool command_pending_{false};
  // Set once the first reply has been read and the climate state initialized from it
  bool have_state_{false};
  // Whether state_ reflects the unit's current settings: set by each status reply, cleared by each command until
  // the first reply after it
  bool state_current_{false};

  // The current state of the extra sensors
  float indoor_temperature_{NAN};
  bool defrosting_{false};
  uint8_t indoor_fan_speed_{0};
  uint8_t outdoor_fan_speed_{0};
  int outdoor_temperature_{0};
  int power_usage_{0};

  // The new command to send to the WYT MCU
  SetCommand command;

#ifdef USE_REMOTE_TRANSMITTER
  RemoteTransmitterBase *transmitter_{nullptr};
  // millis() once the gap after the last IR frame has passed and the next one may start
  uint32_t ir_ready_ms_{0};
  // The latest follow me request, when it was made, and whether it still needs to go out
  bool follow_me_pending_{false};
  uint8_t follow_me_remote_temp_{0};
  bool follow_me_enabled_{false};
  bool follow_me_beeper_{false};
  uint32_t follow_me_requested_ms_{0};

  // Queue the fan and general IR messages the factory remote sends for follow me mode
  void transmit_follow_me_(uint8_t remote_temp, bool follow_me, bool beeper);
  // Send the queued follow me messages once state_ reflects the unit's current settings
  void send_pending_follow_me_();
  // Send one IR frame and note when the next one may follow
  void transmit_ir_frame_(const remote_base::PioneerWytData &data);
  // How long until the gap after the last IR frame has passed
  uint32_t ir_wait_ms_() const;
#endif

  // Update the property if it has changed from previous and set the flag to true
  template<typename T> void update_property_(T &property, const T &value, bool &flag);

  // Update the ancillary sensors
  void update_sensors_();

  // Whether the last follow me request turned it on and is recent enough to still count, see WYT_FOLLOW_ME_MAX_AGE_MS
  bool follow_me_active_() const;
  // The temperature to report: the room sensor while room compensation is on, follow_me_sensor while follow me is
  // active, otherwise the unit's own reading
  float get_current_temperature_();

  // Room compensation, a PI controller. While it's on, the climate's target temperature is the room temperature to
  // hold. The unit is set to that, plus a learned offset for the mode (the I term), plus kp times how far the room is
  // off target (the P term). The P term pushes harder the further off the room is and goes to zero once it's there.
  // Every update the offset moves by ki times how far the room is off target, unless that's within the deadband, so it
  // learns how much warmer than the room the unit's sensor reads. Only heat and cool are compensated; in other modes
  // the unit keeps its setpoint.
  sensor::Sensor *room_sensor_{nullptr};
  switch_::Switch *room_switch_{nullptr};
  sensor::Sensor *room_offset_sensor_{nullptr};
  uint32_t room_update_interval_ms_{5 * 60 * 1000};
  float room_kp_{1.0f};
  // °C added to the offset per hour, per °C the room is off target
  float room_ki_{0.24f};
  float room_deadband_{0.15f};
  bool room_enabled_{true};
  // The room temperature to hold in °C. NAN until set, or until the first state read derives it from the unit's
  // setpoint.
  float room_target_{NAN};
  // How far above the room target to set the unit, per mode, in °C. Start from the configured values.
  float heat_offset_{4.0f};
  float cool_offset_{2.0f};
  // When the room sensor last reported
  uint32_t room_temp_updated_ms_{0};
  ESPPreferenceObject room_target_pref_;
  ESPPreferenceObject room_offsets_pref_;

  bool room_compensation_active_() const { return this->room_sensor_ != nullptr && this->room_enabled_; }
  // Load the saved target and offsets, restore the switch, and start the updates
  void setup_room_compensation_();
  // The room sensor's reading, or NAN if it has none or it's older than WYT_ROOM_TEMP_MAX_AGE_MS
  float room_temperature_() const;
  // The offset for the given mode, or nullptr for a mode that isn't compensated
  float *room_offset_for_(climate::ClimateMode mode);
  // Keep the offset within WYT_ROOM_OFFSET_LIMIT_C and within what keeps the setpoint in the unit's range, so it can't
  // wind up while the setpoint sits at a limit
  void clamp_room_offset_(float &offset) const;
  // The setpoint to give the unit in the given mode, or nothing if compensation leaves the setpoint alone. With hold,
  // the unit's current setpoint is kept until the computed one is WYT_ROOM_SETPOINT_HYSTERESIS_C past the halfway
  // point to the next half degree, so small swings in the room reading can't flip it back and forth every update.
  optional<float> compensated_setpoint_(climate::ClimateMode mode, bool hold = false);
  // With no saved target, start from the room temperature the unit's current setpoint already aims at
  void ensure_room_target_();
  // Learn from the room temperature and send the unit a new setpoint if it changed. Runs every update interval.
  void room_compensation_update_();
  // Send the compensated setpoint if it moved far enough from the unit's current one, see compensated_setpoint_()
  void apply_compensated_setpoint_();
  void publish_room_offset_();
  void save_room_target_();
  void save_room_offsets_();

  // Override control to change settings of the climate device.
  void control(const climate::ClimateCall &call) override;

  // Return the traits of this climate device.
  climate::ClimateTraits traits() override;

  // Switch the climate device to the given custom fan mode.
  void switch_to_custom_fan_mode_(std::string custom_fan_mode);

  // Switch the climate device to the given climate fan mode.
  void switch_to_fan_mode_(climate::ClimateFanMode fan_mode);

  // Switch the climate device to the given climate mode.
  void switch_to_mode_(climate::ClimateMode mode);

  // Switch the climate device to the given climate swing mode.
  void switch_to_swing_mode_(climate::ClimateSwingMode swing_mode);

  // Set the setpoint in the command, unless the unit is already at it
  void switch_to_setpoint_temperature_(float temp_c);
  void set_temperature_(SetCommand &command, const float temp_c);

  // Read and throw away everything in the RX buffer, returning how many bytes that was
  size_t discard_rx_();
  // Discard anything left in the RX buffer and ask the unit for its state. loop() reads the reply.
  void send_query_();
  // Read the reply to the last query and update the climate state from it
  bool read_state_();
  // Set every climate property from the unit's state, used for the first reply after boot
  void init_from_state_();

  // Check whether the settings we report agree with what the unit reports
  bool local_state_matches_device_();

  StateResponse response_from_bytes(const uint8_t buffer[WYT_QUERY_RESPONSE_SIZE]);
  uint8_t response_checksum(const uint8_t buffer[WYT_QUERY_RESPONSE_SIZE]);

  // Checksum message data with XOR
  uint8_t checksum(const SetCommand &command);
  Header new_header(const Source &source, const Dest &dest, const Command &command, const uint8_t size);
  SetCommand command_from_bytes(const uint8_t buffer[WYT_STATE_COMMAND_SIZE]);
  SetCommand command_from_response(const StateResponse &response);

  // Send `command` to the WYT MCU, once the unit has answered the last request
  void send_command();
  // Write `command` to the UART now
  void write_command_();

  binary_sensor::BinarySensor *defrost_binary_sensor_{nullptr};
  sensor::Sensor *indoor_fan_speed_sensor_{nullptr};
  sensor::Sensor *outdoor_fan_speed_sensor_{nullptr};
  sensor::Sensor *outdoor_sensor_{nullptr};
  sensor::Sensor *power_sensor_{nullptr};
  sensor::Sensor *indoor_sensor_{nullptr};
  // The room sensor the follow me readings come from, in °C
  sensor::Sensor *follow_me_sensor_{nullptr};

  /* FIXME: Implement or cleanup
  // The set of standard preset configurations this thermostat supports (Eg. AWAY, ECO, etc)
  std::map<climate::ClimatePreset, WytClimateTargetTempConfig> preset_config_{};
  // The set of custom preset configurations this thermostat supports (eg. "My Custom Preset")
  std::map<std::string, WytClimateTargetTempConfig> custom_preset_config_{};

  // Default standard preset to use on start up
  climate::ClimatePreset default_preset_{};
  // Default custom preset to use on start up
  std::string default_custom_preset_{};

  // If set to DEFAULT_PRESET then the default preset is always used. When MEMORY prior
  // state will attempt to be restored if possible
  thermostat::OnBootRestoreFrom on_boot_restore_from_{thermostat::OnBootRestoreFrom::MEMORY};
  */
};

// Turns room compensation on and off from Home Assistant
class RoomCompensationSwitch : public switch_::Switch, public Parented<WytClimate> {
 protected:
  void write_state(bool state) override { this->parent_->set_room_compensation_enabled(state); }
};

}  // namespace wyt
}  // namespace pioneer
}  // namespace esphome
