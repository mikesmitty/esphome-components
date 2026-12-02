#ifdef USE_REMOTE_TRANSMITTER
#include "wyt_remote.h"
#include "esphome/components/remote_base/pioneer_wyt_protocol.h"
#endif

#include "wyt_climate.h"
#include "esphome/core/log.h"
#include "esphome/core/version.h"

#include <algorithm>
#include <cinttypes>
#include <cfloat>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <stdint.h>

namespace esphome {
namespace pioneer {
namespace wyt {

static const char *const TAG = "pioneer.climate";

void WytClimate::setup() {
  this->set_supported_custom_fan_modes({"Medium-Low", "Medium-High", "Turbo"});
  if (this->room_sensor_ != nullptr)
    this->setup_room_compensation_();
  // The first reply initializes the climate state, see read_state_()
  this->send_query_();
}

void WytClimate::init_from_state_() {
  // Set the current mode
  this->mode = this->get_mode();
  this->action = this->get_action();

  auto f_mode = this->get_pioneer_fan_mode();
  auto c_f_mode = this->get_pioneer_custom_fan_mode();
  if (f_mode.has_value()) {
    this->fan_mode = f_mode.value();
    this->clear_custom_fan_mode_();
  } else if (c_f_mode.has_value()) {
    this->set_custom_fan_mode_(c_f_mode->c_str());
  }

  this->swing_mode = this->get_swing_mode();
  if (this->room_compensation_active_()) {
    this->ensure_room_target_();
    this->target_temperature = this->room_target_;
  } else {
    this->target_temperature = this->get_setpoint();
  }
  this->current_temperature = this->get_current_temperature_();
  this->mismatch_polls_ = 0;

  this->publish_state();
  this->publish_room_offset_();
}

size_t WytClimate::discard_rx_() {
  size_t discarded = 0;
  uint8_t byte;
  while (this->available() && this->read_byte(&byte))
    discarded++;
  return discarded;
}

void WytClimate::send_query_() {
  // Throw away anything still in the RX buffer so the next frame read is the reply to this query. The unit answers
  // every Set command with a status frame of its own, and it answers a query later than the UART read timeout. The
  // old blocking read therefore never got the reply to its own query: it got whichever frame had been queued
  // earlier, and fell another frame behind with every command. The resync then compared those stale frames against
  // the commanded state and reverted Home Assistant before the unit's real state was read.
  size_t stale = this->discard_rx_();
  if (stale > 0)
    ESP_LOGD(TAG, "Discarded %u stale bytes before querying", (unsigned) stale);

  ESP_LOGV(TAG, "Sending query command");
  this->write_array(WYT_QUERY_COMMAND, WYT_QUERY_COMMAND_SIZE);
  this->flush();
  this->awaiting_reply_ = PendingReply::Query;
  this->request_sent_ms_ = millis();
}

void WytClimate::loop() {
  if (this->awaiting_reply_ != PendingReply::None) {
    uint32_t elapsed = millis() - this->request_sent_ms_;
    if (this->available() >= WYT_QUERY_RESPONSE_SIZE) {
      PendingReply reply = this->awaiting_reply_;
      this->awaiting_reply_ = PendingReply::None;
      ESP_LOGV(TAG, "Reply arrived after %u ms", (unsigned) elapsed);
      if (reply == PendingReply::Query) {
        if (this->read_state_()) {
          this->state_current_ = true;
#ifdef USE_REMOTE_TRANSMITTER
          this->send_pending_follow_me_();
#endif
        }
      } else {
        // The unit answers a command with a status frame too. The next query reads the new state instead.
        this->discard_rx_();
      }
    } else if (elapsed >= WYT_REPLY_TIMEOUT_MS) {
      ESP_LOGW(TAG, "No reply to the last %s after %u ms",
               this->awaiting_reply_ == PendingReply::Query ? "status query" : "command", (unsigned) elapsed);
      this->awaiting_reply_ = PendingReply::None;
    } else {
      return;
    }
  }

  if (this->command_pending_)
    this->write_command_();
}

bool WytClimate::read_state_() {
  static uint8_t buf_state_[WYT_QUERY_RESPONSE_SIZE];
  if (!this->read_array(buf_state_, WYT_QUERY_RESPONSE_SIZE))
    return false;

  if (buf_state_[0] != 0xBB) {
    ESP_LOGW(TAG, "Invalid response header: 0x%x", buf_state_[0]);
    this->discard_rx_();
    return false;
  }

  // Check before copying into raw_state_, so a corrupt frame doesn't show up as changes in the next good one's log
  uint8_t checksum = buf_state_[WYT_QUERY_RESPONSE_SIZE - 1];
  if (checksum != this->response_checksum(buf_state_)) {
    ESP_LOGW(TAG, "Checksum mismatch: 0x%x != 0x%x", checksum, this->response_checksum(buf_state_));
    return false;
  }

  bool state_changed = false;                          // FIXME: Cleanup
  for (int i = 0; i < WYT_QUERY_RESPONSE_SIZE; i++) {  // FIXME: Copy the whole array at once later instead of looping
    if (i != 18 && i != 30 && i != 34 && i != 35 && i != 36 && i != 37 && i != 38 && i != 39 && i != 45 && i != 46 &&
        i != 60 && this->raw_state_[i] != buf_state_[i]) {
      ESP_LOGI(TAG, "State changed at %d: 0x%x -> 0x%x", i, this->raw_state_[i], buf_state_[i]);
      state_changed = true;
    }
    this->raw_state_[i] = buf_state_[i];
  }
  if (state_changed) {
    char hex_buf[format_hex_pretty_size(WYT_QUERY_RESPONSE_SIZE)];
    ESP_LOGI(TAG, "Response: %s", format_hex_pretty_to(hex_buf, buf_state_, WYT_QUERY_RESPONSE_SIZE, '.'));
  }

  StateResponse new_state = response_from_bytes(this->raw_state_);
  StateResponse old_state = this->state_;
  this->state_ = new_state;

  if (!this->have_state_) {
    this->have_state_ = true;
    this->init_from_state_();
    return true;
  }

  bool changed{false};

  // Only update control properties if the device state has actually changed.
  // This prevents overwriting the optimistic state set by Home Assistant with
  // the 'old' state from the device during the transition period.
  //
  // The exception is when the unit keeps reporting settings that disagree with what we last commanded. The command
  // was most likely dropped, so after WYT_RESYNC_MISMATCH_POLLS consecutive polls the local state is resynced from
  // the unit instead of leaving Home Assistant showing a state the unit never entered. Tolerating a single
  // mismatched poll avoids reverting on one stale response.
  bool resync = false;
  if (this->local_state_matches_device_()) {
    this->mismatch_polls_ = 0;
  } else if (++this->mismatch_polls_ >= WYT_RESYNC_MISMATCH_POLLS) {
    ESP_LOGW(TAG, "Unit state disagrees with commanded state after %u polls, resyncing", this->mismatch_polls_);
    this->mismatch_polls_ = 0;
    resync = true;
  }

  // 1. Mode (Power + Mode)
  if (resync || new_state.power != old_state.power || new_state.mode != old_state.mode) {
    changed = true;
    this->update_property_(this->mode, this->get_mode(), changed);
  }

  // 2. Fan Mode (FanSpeed + Mute + Turbo)
  if (resync || new_state.fan_speed != old_state.fan_speed || new_state.mute != old_state.mute ||
      new_state.turbo != old_state.turbo) {
    changed = true;
    auto f_mode = this->get_pioneer_fan_mode();
    auto c_f_mode = this->get_pioneer_custom_fan_mode();
    if (f_mode.has_value()) {
      this->update_property_(this->fan_mode, f_mode, changed);
      if (this->has_custom_fan_mode()) {
        this->clear_custom_fan_mode_();
        changed = true;
      }
    } else if (c_f_mode.has_value()) {
      if (!this->has_custom_fan_mode() || (c_f_mode.value() != this->get_custom_fan_mode())) {
        this->set_custom_fan_mode_(c_f_mode->c_str());
        changed = true;
      }
    } else {
      if (this->has_custom_fan_mode()) {
        this->clear_custom_fan_mode_();
        changed = true;
      }
    }
  }

  // 3. Swing Mode (H + V Flow + LeftRight/UpDown specific flows)
  if (resync || new_state.horizontal_flow != old_state.horizontal_flow ||
      new_state.vertical_flow != old_state.vertical_flow || new_state.left_right_flow != old_state.left_right_flow ||
      new_state.up_down_flow != old_state.up_down_flow) {
    changed = true;
    this->update_property_(this->swing_mode, this->get_swing_mode(), changed);
  }

  // 4. Target Temperature (Setpoint Whole + Half)
  // A resync leaves the target alone while the unit is off so a setpoint chosen ahead of turning it on survives. While
  // room compensation is on, the target is the room temperature to hold rather than the unit's setpoint.
  if (!this->room_compensation_active_() &&
      ((resync && new_state.power) || new_state.setpoint_whole != old_state.setpoint_whole ||
       new_state.setpoint_half_digit != old_state.setpoint_half_digit)) {
    changed = true;
    this->update_property_(this->target_temperature, this->get_setpoint(), changed);
  }

  // Always update Read-Only properties (Sensors)
  this->update_property_(this->action, this->get_action(), changed);
  this->update_property_(this->current_temperature, this->get_current_temperature_(), changed);

  if (changed)
    this->publish_state();

  return true;
}

void WytClimate::update() {
  if (this->is_busy()) {
    ESP_LOGD(TAG, "Waiting on busy state to clear, %d cycles left", this->busy_--);
    return;
  }

  // A command waiting to go out is sent first, and its busy window then delays the next query
  if (this->awaiting_reply_ == PendingReply::None && !this->command_pending_)
    this->send_query_();

  // Publish updates for the ancillary sensors once there is a state to publish
  if (this->have_state_)
    this->update_sensors_();
}

template<typename T> void WytClimate::update_property_(T &property, const T &value, bool &flag) {
  if (property != value) {
    property = value;
    flag = true;
  }
}

bool WytClimate::local_state_matches_device_() {
  if (this->mode != this->get_mode())
    return false;
  if (this->swing_mode != this->get_swing_mode())
    return false;
  // The target temperature is only checked while the unit is on, see query_state_(). With room compensation on, the
  // target is the room temperature, and the next update sends the setpoint again if a command didn't take.
  if (this->state_.power && !this->room_compensation_active_() && this->target_temperature != this->get_setpoint())
    return false;

  // Mirror the fan mode mapping in query_state_(): a standard mode wins over a custom one
  auto f_mode = this->get_pioneer_fan_mode();
  if (f_mode.has_value())
    return !this->has_custom_fan_mode() && this->fan_mode == f_mode;
  auto c_f_mode = this->get_pioneer_custom_fan_mode();
  if (c_f_mode.has_value())
    return this->has_custom_fan_mode() && this->get_custom_fan_mode() == c_f_mode.value();
  return !this->has_custom_fan_mode();
}

void WytClimate::update_sensors_() {
  // FIXME: Add deduplicators
  if (this->defrost_binary_sensor_ != nullptr) {
    this->defrosting_ = this->is_defrosting();
    this->defrost_binary_sensor_->publish_state(this->defrosting_);
  }
  if (this->indoor_fan_speed_sensor_ != nullptr && this->indoor_fan_speed_ != this->get_indoor_fan_speed()) {
    this->indoor_fan_speed_ = this->get_indoor_fan_speed();
    this->indoor_fan_speed_sensor_->publish_state(this->indoor_fan_speed_);
  }
  if (this->outdoor_fan_speed_sensor_ != nullptr && this->outdoor_fan_speed_ != this->get_outdoor_fan_speed()) {
    this->outdoor_fan_speed_ = this->get_outdoor_fan_speed();
    this->outdoor_fan_speed_sensor_->publish_state(this->outdoor_fan_speed_);
  }
  if (this->outdoor_sensor_ != nullptr && this->outdoor_temperature_ != this->get_outdoor_temperature()) {
    this->outdoor_temperature_ = this->get_outdoor_temperature();
    this->outdoor_sensor_->publish_state(this->outdoor_temperature_);
  }
  if (this->power_sensor_ != nullptr && this->power_usage_ != this->get_power_usage()) {
    this->power_usage_ = this->get_power_usage();
    this->power_sensor_->publish_state(this->get_power_usage());
  }
  if (this->indoor_sensor_ != nullptr && this->indoor_temperature_ != this->get_temperature()) {
    this->indoor_temperature_ = this->get_temperature();
    this->indoor_sensor_->publish_state(this->indoor_temperature_);
  }
}

bool WytClimate::follow_me_active_() const {
#ifdef USE_REMOTE_TRANSMITTER
  return this->follow_me_enabled_ && millis() - this->follow_me_requested_ms_ < WYT_FOLLOW_ME_MAX_AGE_MS;
#else
  return false;
#endif
}

float WytClimate::get_current_temperature_() {
  if (this->room_compensation_active_()) {
    float room = this->room_temperature_();
    if (!std::isnan(room))
      return room;
  }
  // While follow me is active, report the room sensor the readings come from. In testing the unit gave those readings
  // little weight (see Follow Me in the README), so this shows what was sent, not what the unit regulates on
  if (this->follow_me_sensor_ != nullptr && this->follow_me_active_() && this->follow_me_sensor_->has_state() &&
      !std::isnan(this->follow_me_sensor_->state))
    return this->follow_me_sensor_->state;
  return this->get_temperature();
}

void WytClimate::refresh() {
  // The command is built on top of the unit's last reported state, which is all zeros until the first reply
  if (!this->have_state_) {
    ESP_LOGW(TAG, "Ignoring settings change, no state read from the unit yet");
    return;
  }
  this->command = this->command_from_response(this->state_);

  this->switch_to_mode_(this->mode);
  if (this->has_custom_fan_mode())
    this->switch_to_custom_fan_mode_(this->get_custom_fan_mode());
  else if (this->fan_mode.has_value())
    this->switch_to_fan_mode_(this->fan_mode.value());
  this->switch_to_swing_mode_(this->swing_mode);
  this->validate_target_temperature();
  if (this->room_compensation_active_()) {
    // The target is the room temperature. The unit gets the compensated setpoint for the mode it's going to, or keeps
    // its own in a mode compensation doesn't cover.
    auto setpoint = this->compensated_setpoint_(this->mode);
    if (setpoint.has_value())
      this->switch_to_setpoint_temperature_(*setpoint);
  } else {
    this->switch_to_setpoint_temperature_(this->target_temperature);
  }

  this->send_command();
}

void WytClimate::validate_target_temperature() {
  if (std::isnan(this->target_temperature)) {
    this->target_temperature =
        ((this->get_traits().get_visual_max_temperature() - this->get_traits().get_visual_min_temperature()) / 2) +
        this->get_traits().get_visual_min_temperature();
  } else {
    // target_temperature must be between the visual minimum and the visual maximum
    if (this->target_temperature < this->get_traits().get_visual_min_temperature())
      this->target_temperature = this->get_traits().get_visual_min_temperature();
    if (this->target_temperature > this->get_traits().get_visual_max_temperature())
      this->target_temperature = this->get_traits().get_visual_max_temperature();
  }
}

void WytClimate::control(const climate::ClimateCall &call) {
  /* FIXME: Implement this
  if (call.get_preset().has_value()) {
    // setup_complete_ blocks modifying/resetting the temps immediately after boot
    if (this->setup_complete_) {
      this->change_preset_(*call.get_preset());
    } else {
      this->preset = *call.get_preset();
    }
  }
  */

  climate::ClimateMode previous_mode = this->mode;

  if (call.get_mode().has_value())
    this->mode = *call.get_mode();
  if (call.get_fan_mode().has_value()) {
    this->set_fan_mode_(*call.get_fan_mode());
  }
  if (call.has_custom_fan_mode()) {
    this->set_custom_fan_mode_(call.get_custom_fan_mode());
  }
  if (call.get_swing_mode().has_value())
    this->swing_mode = *call.get_swing_mode();
  if (call.get_target_temperature().has_value()) {
    this->target_temperature = *call.get_target_temperature();
    validate_target_temperature();
    if (this->room_compensation_active_()) {
      this->room_target_ = this->target_temperature;
      this->save_room_target_();
    }
  }

  // make any changes happen
  this->refresh();

  if (this->mode != previous_mode) {
    this->publish_room_offset_();
    // Keep the reported action consistent with the new mode until the next poll reports what the unit is actually
    // doing. The compressor takes a while to (re)start, so anything other than off is reported as idle for now.
    if (this->mode == climate::CLIMATE_MODE_OFF) {
      this->action = climate::CLIMATE_ACTION_OFF;
    } else {
      this->action = climate::CLIMATE_ACTION_IDLE;
    }
  }

  // ClimateCall::perform() does not publish, so without this Home Assistant would only learn about the change once
  // the busy window expires and a poll reports it.
  this->publish_state();
}

climate::ClimateTraits WytClimate::traits() {
  auto traits = climate::ClimateTraits();
  traits.add_feature_flags(climate::CLIMATE_SUPPORTS_ACTION | climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE);

  traits.add_supported_mode(climate::CLIMATE_MODE_AUTO);
  traits.add_supported_mode(climate::CLIMATE_MODE_COOL);
  traits.add_supported_mode(climate::CLIMATE_MODE_DRY);
  traits.add_supported_mode(climate::CLIMATE_MODE_FAN_ONLY);
  traits.add_supported_mode(climate::CLIMATE_MODE_HEAT);

  traits.add_supported_fan_mode(climate::CLIMATE_FAN_AUTO);
  traits.add_supported_fan_mode(climate::CLIMATE_FAN_QUIET);
  traits.add_supported_fan_mode(climate::CLIMATE_FAN_LOW);
  traits.add_supported_fan_mode(climate::CLIMATE_FAN_MEDIUM);
  traits.add_supported_fan_mode(climate::CLIMATE_FAN_HIGH);

  traits.add_supported_swing_mode(climate::CLIMATE_SWING_BOTH);
  traits.add_supported_swing_mode(climate::CLIMATE_SWING_HORIZONTAL);
  traits.add_supported_swing_mode(climate::CLIMATE_SWING_OFF);
  traits.add_supported_swing_mode(climate::CLIMATE_SWING_VERTICAL);

  traits.set_visual_target_temperature_step(1.0);
  traits.set_visual_current_temperature_step(1.0);

  return traits;
}

void WytClimate::switch_to_fan_mode_(climate::ClimateFanMode fan_mode) {
  if (fan_mode == this->get_pioneer_fan_mode()) {
    ESP_LOGI(TAG, "Already in target fan mode %s", LOG_STR_ARG(climate::climate_fan_mode_to_string(fan_mode)));
    return;
  }

  this->command.mute = false;
  this->command.turbo = false;
  switch (fan_mode) {
    case climate::CLIMATE_FAN_LOW:
      this->command.fan_speed = CmdFanSpeed::Low;
      break;
    case climate::CLIMATE_FAN_MEDIUM:
      this->command.fan_speed = CmdFanSpeed::Medium;
      break;
    case climate::CLIMATE_FAN_HIGH:
      this->command.fan_speed = CmdFanSpeed::High;
      break;
    case climate::CLIMATE_FAN_QUIET:
      this->command.fan_speed = CmdFanSpeed::Low;
      this->command.mute = true;
      break;
    case climate::CLIMATE_FAN_AUTO:
    default:
      // we cannot report an invalid mode back to HA (even if it asked for one)
      //  and must assume some valid value
      this->command.fan_speed = CmdFanSpeed::Auto;
      fan_mode = climate::CLIMATE_FAN_AUTO;
  }

  this->set_fan_mode_(fan_mode);
}

void WytClimate::switch_to_custom_fan_mode_(std::string custom_fan_mode) {
  auto current_custom_fan_mode = this->get_pioneer_custom_fan_mode();
  if (current_custom_fan_mode.has_value() && custom_fan_mode == current_custom_fan_mode.value()) {
    ESP_LOGI(TAG, "Already in target custom fan mode %s", custom_fan_mode.c_str());
    return;
  }
  ESP_LOGD(TAG, "Switching custom fan mode from %s to %s",
           current_custom_fan_mode.has_value() ? current_custom_fan_mode.value().c_str() : "None",
           custom_fan_mode.c_str());

  this->command.mute = false;
  this->command.turbo = false;
  if (custom_fan_mode == "Auto") {
    this->command.fan_speed = CmdFanSpeed::Auto;
  } else if (custom_fan_mode == "Quiet") {
    this->command.fan_speed = CmdFanSpeed::Low;
    this->command.mute = true;
  } else if (custom_fan_mode == "Low") {
    this->command.fan_speed = CmdFanSpeed::Low;
  } else if (custom_fan_mode == "Medium-Low") {
    this->command.fan_speed = CmdFanSpeed::MediumLow;
  } else if (custom_fan_mode == "Medium") {
    this->command.fan_speed = CmdFanSpeed::Medium;
  } else if (custom_fan_mode == "Medium-High") {
    this->command.fan_speed = CmdFanSpeed::MediumHigh;
  } else if (custom_fan_mode == "High") {
    this->command.fan_speed = CmdFanSpeed::High;
  } else if (custom_fan_mode == "Turbo") {
    this->command.fan_speed = CmdFanSpeed::High;
    this->command.turbo = true;
  } else {
    // we cannot report an invalid mode back to HA (even if it asked for one)
    //  and must assume some valid value
    this->command.fan_speed = CmdFanSpeed::Auto;
    custom_fan_mode = "Auto";
  }

  this->set_custom_fan_mode_(custom_fan_mode.c_str());
}

void WytClimate::switch_to_mode_(climate::ClimateMode mode) {
  if (mode == this->get_mode()) {
    ESP_LOGI(TAG, "Already in target mode %s", LOG_STR_ARG(climate::climate_mode_to_string(mode)));
    return;
  }

  this->command.power = true;
  switch (mode) {
    case climate::CLIMATE_MODE_OFF:
      this->command.mode = CmdMode::Off;
      this->command.power = false;
      break;
    case climate::CLIMATE_MODE_COOL:
      this->command.mode = CmdMode::Cool;
      break;
    case climate::CLIMATE_MODE_HEAT:
      this->command.mode = CmdMode::Heat;
      break;
    case climate::CLIMATE_MODE_FAN_ONLY:
      this->command.mode = CmdMode::Fan;
      break;
    case climate::CLIMATE_MODE_DRY:
      this->command.mode = CmdMode::Dry;
      break;
    case climate::CLIMATE_MODE_AUTO:
    default:
      // we cannot report an invalid mode back to HA (even if it asked for one)
      //  and must assume some valid value
      this->command.mode = CmdMode::Auto;
      mode = climate::CLIMATE_MODE_AUTO;
  }

  this->mode = mode;
}

void WytClimate::switch_to_swing_mode_(climate::ClimateSwingMode swing_mode) {
  if (swing_mode == this->get_swing_mode()) {
    ESP_LOGI(TAG, "Already in target swing mode %s", LOG_STR_ARG(climate::climate_swing_mode_to_string(swing_mode)));
    return;
  }

  switch (swing_mode) {
    case climate::CLIMATE_SWING_BOTH:
      this->command.horizontal_flow = true;
      this->command.left_right_flow = LeftRightFlow::LeftRightFlow;
      this->command.up_down_flow = UpDownFlow::UpDownFlow;
      this->command.vertical_flow = VerticalFlow::On;
      break;
    case climate::CLIMATE_SWING_HORIZONTAL:
      this->command.horizontal_flow = true;
      this->command.left_right_flow = LeftRightFlow::LeftRightFlow;
      this->command.up_down_flow = UpDownFlow::Auto;
      this->command.vertical_flow = VerticalFlow::Off;
      break;
    case climate::CLIMATE_SWING_VERTICAL:
      this->command.horizontal_flow = false;
      this->command.left_right_flow = LeftRightFlow::Auto;
      this->command.up_down_flow = UpDownFlow::UpDownFlow;
      this->command.vertical_flow = VerticalFlow::On;
      break;
    case climate::CLIMATE_SWING_OFF:
    default:
      // we cannot report an invalid mode back to HA (even if it asked for one)
      //  and must assume some valid value
      this->command.horizontal_flow = false;
      this->command.left_right_flow = LeftRightFlow::Auto;
      this->command.up_down_flow = UpDownFlow::Auto;
      this->command.vertical_flow = VerticalFlow::Off;
      swing_mode = climate::CLIMATE_SWING_OFF;
  }
  this->swing_mode = swing_mode;
}

void WytClimate::switch_to_setpoint_temperature_(float temp_c) {
  if (temp_c == this->get_setpoint()) {
    ESP_LOGD(TAG, "Already set to target temperature %.1f", temp_c);
    return;
  }
  this->set_temperature_(this->command, temp_c);
}

void WytClimate::dump_config() {
  LOG_CLIMATE("", "WytClimate", this);
  if (this->room_sensor_ != nullptr) {
    ESP_LOGCONFIG(TAG,
                  "  Room compensation:\n"
                  "    Update interval: %" PRIu32 " s\n"
                  "    Kp: %.3f\n"
                  "    Ki: %.3f per hour\n"
                  "    Deadband: %.2f°C\n"
                  "    Room target: %.2f°C\n"
                  "    Heat offset: %+.2f°C\n"
                  "    Cool offset: %+.2f°C",
                  this->room_update_interval_ms_ / 1000, this->room_kp_, this->room_ki_, this->room_deadband_,
                  this->room_target_, this->heat_offset_, this->cool_offset_);
    LOG_SWITCH("    ", "Switch", this->room_switch_);
    LOG_SENSOR("    ", "Offset", this->room_offset_sensor_);
  }
}

void WytClimate::setup_room_compensation_() {
  this->room_sensor_->add_on_state_callback([this](float) { this->room_temp_updated_ms_ = millis(); });

  // The learned offsets are keyed on the configured starting ones, so changing those in the config starts over
  uint32_t heat_bits, cool_bits;
  memcpy(&heat_bits, &this->heat_offset_, sizeof(heat_bits));
  memcpy(&cool_bits, &this->cool_offset_, sizeof(cool_bits));
  uint32_t offsets_key = fnv1_hash_extend(fnv1_hash_extend(WYT_ROOM_PREF_KEY, heat_bits), cool_bits);
#if ESPHOME_VERSION_CODE >= VERSION_CODE(2026, 7, 0)
  this->room_target_pref_ = this->make_entity_preference<float>(WYT_ROOM_PREF_KEY);
  this->room_offsets_pref_ = this->make_entity_preference<RoomOffsets>(offsets_key);
#else
  uint32_t hash = this->get_preference_hash();
  this->room_target_pref_ = global_preferences->make_preference<float>(hash ^ WYT_ROOM_PREF_KEY);
  this->room_offsets_pref_ = global_preferences->make_preference<RoomOffsets>(hash ^ offsets_key);
#endif

  float target;
  if (this->room_target_pref_.load(&target) && !std::isnan(target))
    this->room_target_ = target;
  RoomOffsets offsets;
  if (this->room_offsets_pref_.load(&offsets) && !std::isnan(offsets.heat) && !std::isnan(offsets.cool)) {
    this->heat_offset_ = offsets.heat;
    this->cool_offset_ = offsets.cool;
  }

  if (this->room_switch_ != nullptr) {
    this->room_enabled_ = this->room_switch_->get_initial_state_with_restore_mode().value_or(true);
    this->room_switch_->publish_state(this->room_enabled_);
  }

  this->set_interval("room_compensation", this->room_update_interval_ms_,
                     [this]() { this->room_compensation_update_(); });
}

void WytClimate::set_room_compensation_enabled(bool enabled) {
  if (this->room_switch_ != nullptr)
    this->room_switch_->publish_state(enabled);
  if (enabled == this->room_enabled_)
    return;
  this->room_enabled_ = enabled;
  ESP_LOGI(TAG, "Room compensation %s", enabled ? "on" : "off");
  // Before the first state read, init_from_state_() picks this up
  if (!this->have_state_)
    return;

  if (enabled) {
    this->ensure_room_target_();
    this->target_temperature = this->room_target_;
    this->publish_room_offset_();
    this->apply_compensated_setpoint_();
  } else {
    // The unit keeps the setpoint it was last given, and the climate goes back to showing it
    this->target_temperature = this->get_setpoint();
  }
  this->mismatch_polls_ = 0;
  this->current_temperature = this->get_current_temperature_();
  this->publish_state();
}

float WytClimate::room_temperature_() const {
  if (this->room_sensor_ == nullptr || !this->room_sensor_->has_state() || std::isnan(this->room_sensor_->state) ||
      millis() - this->room_temp_updated_ms_ > WYT_ROOM_TEMP_MAX_AGE_MS)
    return NAN;
  return this->room_sensor_->state;
}

float *WytClimate::room_offset_for_(climate::ClimateMode mode) {
  switch (mode) {
    case climate::CLIMATE_MODE_HEAT:
      return &this->heat_offset_;
    case climate::CLIMATE_MODE_COOL:
      return &this->cool_offset_;
    default:
      return nullptr;
  }
}

void WytClimate::clamp_room_offset_(float &offset) const {
  float low = std::max(-WYT_ROOM_OFFSET_LIMIT_C, WYT_SETPOINT_MIN_C - this->room_target_);
  float high = std::min(WYT_ROOM_OFFSET_LIMIT_C, WYT_SETPOINT_MAX_C - this->room_target_);
  // A target outside the unit's range leaves no room either way, so pin the offset to the near edge
  if (low > high)
    low = high;
  offset = std::clamp(offset, low, high);
}

optional<float> WytClimate::compensated_setpoint_(climate::ClimateMode mode, bool hold) {
  float *offset = this->room_offset_for_(mode);
  if (!this->room_compensation_active_() || offset == nullptr || std::isnan(this->room_target_))
    return {};
  float setpoint = this->room_target_ + *offset;
  // Without a current room reading the P term is left out. The learned offset still applies, so a new target takes
  // effect either way.
  float room = this->room_temperature_();
  if (!std::isnan(room))
    setpoint += this->room_kp_ * (this->room_target_ - room);
  setpoint = std::clamp(setpoint, WYT_SETPOINT_MIN_C, WYT_SETPOINT_MAX_C);
  float current = this->get_setpoint();
  if (hold && std::fabs(setpoint - current) <= 0.25f + WYT_ROOM_SETPOINT_HYSTERESIS_C)
    return current;
  // The unit takes half degrees
  return roundf(setpoint * 2.0f) / 2.0f;
}

void WytClimate::ensure_room_target_() {
  if (!std::isnan(this->room_target_))
    return;
  // Turning compensation on for the first time starts from the room temperature the unit's setpoint already aims at
  float *offset = this->room_offset_for_(this->get_mode());
  float start = this->get_setpoint() - (offset != nullptr ? *offset : this->heat_offset_);
  this->room_target_ = roundf(start * 2.0f) / 2.0f;
  ESP_LOGI(TAG, "Room compensation: starting with a room target of %.1f°C", this->room_target_);
  this->save_room_target_();
}

void WytClimate::room_compensation_update_() {
  float *offset = this->room_offset_for_(this->mode);
  if (!this->have_state_ || !this->room_compensation_active_() || offset == nullptr)
    return;

  float room = this->room_temperature_();
  if (std::isnan(room)) {
    ESP_LOGW(TAG, "Room compensation: no current room temperature, holding the offset at %+.2f°C", *offset);
  } else {
    float error = this->room_target_ - room;
    if (std::fabs(error) > this->room_deadband_) {
      // ki is per hour, so the offset learns at the same rate whatever the update interval
      *offset += this->room_ki_ * error * (this->room_update_interval_ms_ / 3600000.0f);
      this->clamp_room_offset_(*offset);
      this->save_room_offsets_();
    }
    ESP_LOGD(TAG, "Room compensation: room %.2f°C, target %.2f°C, offset %+.2f°C, P term %+.2f°C", room,
             this->room_target_, *offset, this->room_kp_ * error);
  }
  this->publish_room_offset_();
  this->apply_compensated_setpoint_();
}

void WytClimate::apply_compensated_setpoint_() {
  auto setpoint = this->compensated_setpoint_(this->mode, true);
  if (!setpoint.has_value() || *setpoint == this->get_setpoint())
    return;
  float room = this->room_temperature_();
  ESP_LOGI(TAG, "Room compensation: setting the unit to %.1f°C (room %.2f°C, target %.2f°C, offset %+.2f°C)",
           *setpoint, room, this->room_target_, *this->room_offset_for_(this->mode));
  // refresh() works the setpoint out again without the hold, which gives the same half degree once it's moved this far
  this->refresh();
}

void WytClimate::publish_room_offset_() {
  float *offset = this->room_offset_for_(this->mode);
  if (this->room_offset_sensor_ != nullptr && this->room_compensation_active_() && offset != nullptr)
    this->room_offset_sensor_->publish_state(*offset);
}

void WytClimate::save_room_target_() { this->room_target_pref_.save(&this->room_target_); }

void WytClimate::save_room_offsets_() {
  RoomOffsets offsets{this->heat_offset_, this->cool_offset_};
  this->room_offsets_pref_.save(&offsets);
}

uint8_t WytClimate::checksum(const SetCommand &command) {
  uint8_t result = 0;
  // Skip the magic byte
  for (size_t i = 0; i < WYT_STATE_COMMAND_SIZE - 1; ++i) {
    result ^= command.bytes[i];
  }
  return result;
}

Header WytClimate::new_header(const Source &source, const Dest &dest, const Command &command, const uint8_t size) {
  Header header;
  header.magic = 0xbb;
  header.source = source;
  header.dest = dest;
  header.command = command;
  header.length = size;
  return header;
}

SetCommand WytClimate::command_from_bytes(const uint8_t buffer[WYT_STATE_COMMAND_SIZE]) {
  SetCommand command = {};
  memcpy(command.bytes, buffer, WYT_STATE_COMMAND_SIZE);
  return command;
}

SetCommand WytClimate::command_from_response(const StateResponse &response) {
  SetCommand command = {};

  Header header = this->new_header(Source::Controller, Dest::Appliance, Command::Set, 0x1d);
  command.header = header;
  command.eco = response.eco;
  command.display = this->enable_display_;
  command.beeper = this->enable_beeper_;
  command.gen_mode = 0x0;  // FIXME: Always disable gen_mode for now
  command.power = response.power;
  command.mute = response.mute;
  command.turbo = response.turbo;
  command.health = response.health;
  switch (response.mode) {
    case Mode::Auto:
      command.mode = CmdMode::Auto;
      break;
    case Mode::Cool:
      command.mode = CmdMode::Cool;
      break;
    case Mode::Dry:
      command.mode = CmdMode::Dry;
      break;
    case Mode::Fan:
      command.mode = CmdMode::Fan;
      break;
    case Mode::Heat:
      command.mode = CmdMode::Heat;
      break;
  }
  command.freeze_protection = response.freeze_protection;
  switch (response.fan_speed) {
    case FanSpeed::Auto:
      command.fan_speed = CmdFanSpeed::Auto;
      break;
    case FanSpeed::Low:
      command.fan_speed = CmdFanSpeed::Low;
      break;
    case FanSpeed::MediumLow:
      command.fan_speed = CmdFanSpeed::MediumLow;
      break;
    case FanSpeed::Medium:
      command.fan_speed = CmdFanSpeed::Medium;
      break;
    case FanSpeed::MediumHigh:
      command.fan_speed = CmdFanSpeed::MediumHigh;
      break;
    case FanSpeed::High:
      command.fan_speed = CmdFanSpeed::High;
      break;
  }
  this->set_temperature_(command, this->get_setpoint());
  command.unknown9[0] = 0x80;
  // command.unknown11[0-9] = 0x15;  // FIXME: This value is returned in byte 20+offset, no changes
  command.sleep = response.sleep;
  // command.timer_enabled = response.timer_enabled; // FIXME
  // command.timer_enabled = false;
  // command.unknown9[1] = 0x05;  // FIXME: Testing if this is timer hours
  // command.unknown9[2] = 0x30;  // FIXME: Testing if this is timer minutes
  command.horizontal_flow = response.horizontal_flow;
  command.left_right_flow = static_cast<LeftRightFlow>(static_cast<uint8_t>(response.left_right_flow) | 0x80);
  command.up_down_flow = response.up_down_flow;
  command.vertical_flow = response.vertical_flow ? VerticalFlow::On : VerticalFlow::Off;
  command.checksum = checksum(command);
  return command;
}

void WytClimate::send_command() {
  // A command sent while the unit was still answering a query has been seen to go ignored, and the resync then
  // reverts Home Assistant, so loop() sends it once the reply is in. Further changes made in the meantime update
  // `command` and go out with it.
  this->command_pending_ = true;
  if (this->awaiting_reply_ != PendingReply::None) {
    ESP_LOGD(TAG, "Waiting for the unit to finish answering before sending the command");
    return;
  }
  this->write_command_();
}

void WytClimate::write_command_() {
  this->command_pending_ = false;
  SetCommand &command = this->command;
  command.left_right_flow = static_cast<LeftRightFlow>(static_cast<uint8_t>(command.left_right_flow) | 0x80);
  command.checksum = this->checksum(command);
  char hex_buf[format_hex_pretty_size(WYT_STATE_COMMAND_SIZE)];
  ESP_LOGI(TAG, "Send: %s", format_hex_pretty_to(hex_buf, command.bytes, WYT_STATE_COMMAND_SIZE, '.'));
  this->discard_rx_();
  this->write_array(command.bytes, WYT_STATE_COMMAND_SIZE);
  this->flush();
  this->awaiting_reply_ = PendingReply::Command;
  this->request_sent_ms_ = millis();
  this->state_current_ = false;
#ifdef USE_REMOTE_TRANSMITTER
  // IR frames still waiting to go out were built from the settings this command replaces and would put them back.
  // A command also appears to take the unit out of follow me, so put that back too if the unit stays on and the
  // reading is recent. Either goes out once the unit reports the new settings.
  bool ir_queued = this->cancel_timeout("ir_fan");
  ir_queued |= this->cancel_timeout("ir_general");
  bool reassert = this->follow_me_active_() && this->mode != climate::CLIMATE_MODE_OFF;
  if (ir_queued || reassert) {
    ESP_LOGD(TAG, "Sending IR follow me again once the unit reports this command's settings");
    this->follow_me_pending_ = true;
  }
#endif
  /*
  Wait N cycles to publish state after sending a command to reduce flip-flopping in the UI
  when changing multiple options in quick succession.
  */
  this->busy_ = this->command_delay_;
  // A new command starts a new transition, so restart the disagreement count
  this->mismatch_polls_ = 0;
}

StateResponse WytClimate::response_from_bytes(const uint8_t buffer[WYT_QUERY_RESPONSE_SIZE]) {
  StateResponse response = {};
  memcpy(response.bytes, buffer, WYT_QUERY_RESPONSE_SIZE);
  return response;
}

uint8_t WytClimate::response_checksum(const uint8_t buffer[WYT_QUERY_RESPONSE_SIZE]) {
  uint8_t result = 0;
  // Skip the magic byte
  for (size_t i = 0; i < WYT_QUERY_RESPONSE_SIZE - 1; ++i) {
    result ^= buffer[i];
  }
  return result;
}

climate::ClimateAction WytClimate::get_action() {
  if (!this->state_.power)
    return climate::CLIMATE_ACTION_OFF;
  if (this->state_.outdoor_fan_speed == 0 || this->state_.outdoor_unit_status != OutdoorStatus::Running)
    return climate::CLIMATE_ACTION_IDLE;
  switch (this->get_mode()) {
    case climate::CLIMATE_MODE_HEAT:
      return climate::CLIMATE_ACTION_HEATING;
    case climate::CLIMATE_MODE_COOL:
      return climate::CLIMATE_ACTION_COOLING;
    case climate::CLIMATE_MODE_DRY:
      return climate::CLIMATE_ACTION_DRYING;
    case climate::CLIMATE_MODE_FAN_ONLY:
      return climate::CLIMATE_ACTION_FAN;
    default:
      ESP_LOGE(TAG, "Unknown mode: %s", LOG_STR_ARG(climate::climate_mode_to_string(this->get_mode())));
      return climate::CLIMATE_ACTION_OFF;
  }
}

climate::ClimateMode WytClimate::get_mode() {
  if (!this->state_.power)
    return climate::CLIMATE_MODE_OFF;
  switch (this->state_.mode) {
    case Mode::Auto:
      return climate::CLIMATE_MODE_AUTO;
    case Mode::Cool:
      return climate::CLIMATE_MODE_COOL;
    case Mode::Dry:
      return climate::CLIMATE_MODE_DRY;
    case Mode::Fan:
      return climate::CLIMATE_MODE_FAN_ONLY;
    case Mode::Heat:
      return climate::CLIMATE_MODE_HEAT;
    default:
      ESP_LOGE(TAG, "Unknown mode: %d", this->state_.mode);
      return climate::CLIMATE_MODE_OFF;
  }
}

optional<std::string> WytClimate::get_pioneer_custom_fan_mode() {
  switch (this->state_.fan_speed) {
    case FanSpeed::Auto:
      return optional<std::string>("Auto");
    case FanSpeed::Low:
      if (this->state_.mute)
        return optional<std::string>("Quiet");
      return optional<std::string>("Low");
    case FanSpeed::MediumLow:
      return optional<std::string>("Medium-Low");
    case FanSpeed::Medium:
      return optional<std::string>("Medium");
    case FanSpeed::MediumHigh:
      return optional<std::string>("Medium-High");
    case FanSpeed::High:
      if (this->state_.turbo)
        return optional<std::string>("Turbo");
      return optional<std::string>("High");
    default:
      return optional<std::string>();
  }
}

optional<climate::ClimateFanMode> WytClimate::get_pioneer_fan_mode() {
  switch (this->state_.fan_speed) {
    case FanSpeed::Low:
      if (this->state_.mute)
        return climate::CLIMATE_FAN_QUIET;
      return climate::CLIMATE_FAN_LOW;
    case FanSpeed::Medium:
      return climate::CLIMATE_FAN_MEDIUM;
    case FanSpeed::High:
      return climate::CLIMATE_FAN_HIGH;
    case FanSpeed::Auto:
      return climate::CLIMATE_FAN_AUTO;
    default:
      return optional<climate::ClimateFanMode>();
  }
}

climate::ClimateSwingMode WytClimate::get_swing_mode() {
  bool left_right = (this->state_.left_right_flow == LeftRightFlow::LeftRightFlow);
  bool up_down = (this->state_.up_down_flow == UpDownFlow::UpDownFlow);

  if (left_right && up_down)
    return climate::CLIMATE_SWING_BOTH;
  else if (left_right)
    return climate::CLIMATE_SWING_HORIZONTAL;
  else if (up_down)
    return climate::CLIMATE_SWING_VERTICAL;
  return climate::CLIMATE_SWING_OFF;
}

float WytClimate::get_setpoint() {
  return 16 + this->state_.setpoint_whole + (this->state_.setpoint_half_digit ? 0.5 : 0);
}

/*
Byte 17 holds (°C + 20) / 0.4, which is 2.5 counts per degree. The unit only ever reports whole °C, so odd degrees
come out at a half count. Byte 17 holds the whole part, and byte 18 bit 3 is set for the half. Decoding byte 17 alone
reads odd degrees 0.2°C low (25°C showed as 24.8). Calibration points from the app, all whole °C:
Byte 17, App, °C, Byte 18 bit 3
0x69: 105, 72F, 22, 0
0x6b: 107, 73F, 23, 1
0x6e: 110, 75F, 24, 0
0x70: 112, 77F, 25, 1
0x73: 115, 79F, 26, 0
*/
float WytClimate::get_temperature() {
  // In half counts, so whole degrees divide out exactly: (2 * 112 + 1 - 100) / 5 = 25
  int half_counts = 2 * this->state_.indoor_temp_base + (this->state_.indoor_temp_half ? 1 : 0);
  return (half_counts - 100) / 5.0f;
}

void WytClimate::set_temperature_(SetCommand &command, const float temp_c) {
  // Double before rounding because 77F/24.94°C * 2 = 49.88, which is cast to 49, adding extra setpoint bumps
  float temp_double_float = temp_c * 2;
  uint8_t temp_double = round(temp_double_float);
  uint8_t temp_whole = temp_double / 2;
  bool temp_half = temp_double % 2;
  command.setpoint_whole = 0x6f - temp_whole;
  command.setpoint_half_digit = temp_half;
}

#ifdef USE_REMOTE_TRANSMITTER
IrFanCommand WytClimate::get_fan_command_from_state() {
  IrFanCommand command = {IrHeader{
      WYT_REMOTE_HEADER_MAGIC[0],
      WYT_REMOTE_HEADER_MAGIC[1],
      WYT_REMOTE_HEADER_MAGIC[2],
      uint8_t(IrCommandType::Fan),
  }};

  switch (this->state_.fan_speed) {
    case FanSpeed::Low:
      command.fan_speed = IrFanSpeed::Low;
      break;
    case FanSpeed::MediumLow:
      command.fan_speed = IrFanSpeed::MediumLow;
      break;
    case FanSpeed::Medium:
      command.fan_speed = IrFanSpeed::Medium;
      break;
    case FanSpeed::MediumHigh:
      command.fan_speed = IrFanSpeed::MediumHigh;
      break;
    case FanSpeed::High:
      command.fan_speed = IrFanSpeed::High;
      break;
    case FanSpeed::Auto:
    default:
      command.fan_speed = IrFanSpeed::Auto;
  }
  command.unknown2 = 1;
  command.mute = this->state_.mute;  // AKA silent mode
  command.swing = (this->state_.horizontal_flow ? WYT_IR_FAN_SWING_HORIZONTAL : 0) |
                  (this->state_.vertical_flow ? WYT_IR_FAN_SWING_VERTICAL : 0);
  // Byte 8 is 0xC0 in every FAN message captured from the factory remote, regardless of the other settings in the
  // message. The unit silently ignores the whole transmission without it.
  command.unknown5 = 0xC0;
  return command;
}

IrGeneralCommand WytClimate::get_general_command_from_state() {
  IrGeneralCommand command = {IrHeader{
      WYT_REMOTE_HEADER_MAGIC[0],
      WYT_REMOTE_HEADER_MAGIC[1],
      WYT_REMOTE_HEADER_MAGIC[2],
      uint8_t(IrCommandType::General),
  }};

  command.power = this->state_.power;
  command.timer = this->state_.timer_enabled;
  command.beeper = this->enable_beeper_;
  command.disable_display = !this->enable_display_;
  command.eco = this->state_.eco;

  // Every setting comes from what the unit last reported, so a follow me frame never changes anything else. Taking
  // the mode and setpoint from Home Assistant instead could send a setting the unit never applied, or a setpoint
  // whose whole and half degrees came from different sides.
  climate::ClimateMode mode = this->get_mode();
  switch (mode) {
    case climate::CLIMATE_MODE_COOL:
      command.mode = IrMode::Cool;
      break;
    case climate::CLIMATE_MODE_DRY:
      command.mode = IrMode::Dry;
      break;
    case climate::CLIMATE_MODE_FAN_ONLY:
      command.mode = IrMode::Fan;
      break;
    case climate::CLIMATE_MODE_HEAT:
      command.mode = IrMode::Heat;
      break;
    case climate::CLIMATE_MODE_AUTO:
    default:
      command.mode = IrMode::Auto;
  }

  command.health = this->state_.health;
  command.turbo = this->state_.turbo;
  if (this->state_.turbo)
    command.aux_mode = IrAuxMode::Turbo;
  else if (this->state_.sleep != SleepMode::Off)
    command.aux_mode = IrAuxMode::Sleep;
  else if (mode == climate::CLIMATE_MODE_DRY)
    command.aux_mode = IrAuxMode::Dry;

  if (this->state_.up_down_flow == UpDownFlow::UpDownFlow)
    command.up_down_flow = IrUpDownFlow::UpDownFlow;
  // The factory remote sends Off (0x10) rather than 0x00 when horizontal swing is off
  command.left_right_flow = this->state_.left_right_flow == LeftRightFlow::LeftRightFlow
                                ? IrLeftRightFlow::LeftRightFlow
                                : IrLeftRightFlow::Off;

  command.setpoint_whole_number = 31 - static_cast<uint8_t>(this->get_setpoint());
  command.setpoint_half_digit = this->state_.setpoint_half_digit;
  return command;
}

void WytClimate::transmit_follow_me_(uint8_t remote_temp, bool follow_me, bool beeper) {
  // A newer request replaces one still being held
  this->follow_me_remote_temp_ = remote_temp;
  this->follow_me_enabled_ = follow_me;
  this->follow_me_beeper_ = beeper;
  this->follow_me_requested_ms_ = millis();
  this->follow_me_pending_ = true;
  if (!this->state_current_)
    ESP_LOGD(TAG, "Holding IR follow me until the unit reports its current settings");
  this->send_pending_follow_me_();
}

void WytClimate::send_pending_follow_me_() {
  // The IR frames carry every setting, built from the unit's last reported state. Until the first reply that state
  // is all zeros, power off included, and after a command it holds the settings the command replaced. Sending then
  // would switch the unit off or undo the command, so wait for the next reply.
  if (!this->follow_me_pending_ || !this->state_current_)
    return;
  this->follow_me_pending_ = false;

  IrFanCommand fan_command = this->get_fan_command_from_state();
  IrGeneralCommand general_command = this->get_general_command_from_state();

  general_command.remote_temp = this->follow_me_remote_temp_;
  general_command.follow_me = this->follow_me_enabled_;
  general_command.beeper = this->enable_beeper_ || this->follow_me_beeper_;

  remote_base::PioneerWytData fan_data(
      std::vector<uint8_t>(fan_command.bytes, fan_command.bytes + WYT_REMOTE_COMMAND_SIZE));
  remote_base::PioneerWytData general_data(
      std::vector<uint8_t>(general_command.bytes, general_command.bytes + WYT_REMOTE_COMMAND_SIZE));
  // encode() sends the bytes as given, so fill in the checksum first or the unit drops the frame
  fan_data.finalize();
  general_data.finalize();

  // The fan frame always goes first, then the general frame after a gap. The timeouts are named, so a newer call
  // replaces a sequence that hasn't finished going out instead of interleaving with it
  this->cancel_timeout("ir_general");
  this->set_timeout("ir_fan", this->ir_wait_ms_(), [this, fan_data, general_data]() {
    this->transmit_ir_frame_(fan_data);
    this->set_timeout("ir_general", this->ir_wait_ms_(),
                      [this, general_data]() { this->transmit_ir_frame_(general_data); });
  });
}

void WytClimate::transmit_ir_frame_(const remote_base::PioneerWytData &data) {
  auto transmit = this->transmitter_->transmit();
  remote_base::PioneerWytProtocol().encode(transmit.get_data(), data);
  uint32_t frame_us = 0;
  for (int32_t duration : transmit.get_data()->get_data())
    frame_us += std::abs(duration);

  // perform() returns once the frame is out in blocking mode but right away in non-blocking mode (the ESP32
  // default), so time the gap from the start of the frame rather than from when perform() returns
  uint32_t start = millis();
  transmit.perform();
  this->ir_ready_ms_ = start + (frame_us + 999) / 1000 + WYT_IR_FRAME_GAP_MS;
}

uint32_t WytClimate::ir_wait_ms_() const {
  int32_t wait = static_cast<int32_t>(this->ir_ready_ms_ - millis());
  return wait > 0 ? static_cast<uint32_t>(wait) : 0;
}
#endif

void WytClimate::do_remote_temp(float temp_c, bool beeper) {
#ifdef USE_REMOTE_TRANSMITTER
  if (std::isnan(temp_c)) {
    ESP_LOGW(TAG, "Ignoring remote temp action without a temperature");
    return;
  }
  uint8_t remote_temp = static_cast<uint8_t>(round(temp_c));
  ESP_LOGD(TAG, "Remote temp action called with: %0.1f °C, rounded to: %u °C", temp_c, remote_temp);
  this->transmit_follow_me_(remote_temp, true, beeper);
#else
  ESP_LOGW(TAG, "Action needs remote_transmitter component");
#endif
}

void WytClimate::do_follow_me_off(bool beeper) {
#ifdef USE_REMOTE_TRANSMITTER
  // The factory remote leaves follow me mode with the follow_me flag cleared and a remote temp of 0
  ESP_LOGD(TAG, "Follow me off action called");
  this->transmit_follow_me_(0, false, beeper);
#else
  ESP_LOGW(TAG, "Action needs remote_transmitter component");
#endif
}

}  // namespace wyt
}  // namespace pioneer
}  // namespace esphome