#include "Copter.h"
#include "tilt_guided_geometry.h"

#if MODE_TILT_GUIDED_ENABLED == ENABLED
bool ModeTiltGuided::init(bool /*ignore_checks*/)
{
    const AP_Arming::Method arm_method = copter.arming.last_arm_method();
    if (!motors->armed() ||
        (arm_method != AP_Arming::Method::RUDDER && arm_method != AP_Arming::Method::AUXSWITCH)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "TGUI entry: arm using RC first");
        return false;
    }

    // AirMode can request full spool at idle. Use the native landing flags
    // and pilot demand to guard the ground handover independently of spool.
    if (copter.flightmode->is_taking_off() || copter.flightmode->is_landing()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "TGUI entry: takeoff or landing in progress");
        return false;
    }
    if (!copter.ap.land_complete || !copter.ap.land_complete_maybe) {
        gcs().send_text(MAV_SEVERITY_WARNING, "TGUI entry: ground not confirmed");
        return false;
    }
    if (copter.flightmode->has_manual_throttle() && copter.channel_throttle->get_control_in() != 0) {
        gcs().send_text(MAV_SEVERITY_WARNING, "TGUI entry: lower throttle");
        return false;
    }

    if (!copter.position_ok() || !copter.ekf_alt_ok() ||
        !std::isfinite(copter.g.tilt_guided_timeout.get())) {
        gcs().send_text(MAV_SEVERITY_WARNING, "TGUI entry: check EKF or TG_TIMEOUT");
        return false;
    }
    _stream.reset();
    _paused = false;
    _reference_loaded = false;
    _launch_stage = LaunchStage::GROUND;
    _launch_target_cm.zero();
    _last_log_ms = _last_state_log_ms = AP_HAL::millis() - 20U;
    pos_control->set_max_speed_accel_xy(wp_nav->get_default_speed_xy(), wp_nav->get_wp_acceleration());
    pos_control->set_correction_speed_accel_xy(wp_nav->get_default_speed_xy(), wp_nav->get_wp_acceleration());
    pos_control->set_max_speed_accel_z(wp_nav->get_default_speed_down(), wp_nav->get_default_speed_up(), wp_nav->get_accel_z());
    pos_control->set_correction_speed_accel_z(wp_nav->get_default_speed_down(), wp_nav->get_default_speed_up(), wp_nav->get_accel_z());
    if (!pos_control->is_active_z()) {
        pos_control->init_z_controller();
    }
    pos_control->init_xy_controller();
    return true;
}

void ModeTiltGuided::exit()
{
    _launch_stage = LaunchStage::GROUND;
    _stream.reset();
    _paused = false;
    _reference_loaded = false;
}

bool ModeTiltGuided::allows_arming(AP_Arming::Method method) const
{
    // Reuse the native Guided arming policy, including GUID_OPTIONS.
    return copter.mode_guided.allows_arming(method);
}

bool ModeTiltGuided::is_taking_off() const
{
    return _launch_stage == LaunchStage::TAKEOFF;
}

bool ModeTiltGuided::do_user_takeoff_start(float takeoff_alt_cm)
{
    // The common takeoff path checks arming, landing and motor interlock.
    if (_launch_stage != LaunchStage::GROUND || !copter.ap.land_complete_maybe) {
        gcs().send_text(MAV_SEVERITY_WARNING, "TGUI takeoff: not ready on ground");
        return false;
    }
    if (!copter.position_ok() || !copter.ekf_alt_ok()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "TGUI takeoff: EKF position or height invalid");
        return false;
    }
    if (!std::isfinite(takeoff_alt_cm) || takeoff_alt_cm <= float(INT32_MIN) ||
        takeoff_alt_cm >= float(INT32_MAX)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "TGUI takeoff: invalid target altitude");
        return false;
    }
    // NAV_TAKEOFF is relative to Home, not to the EKF origin. Deliberately
    // exclude Guided's rangefinder terrain interpretation for this local path.
    Location target = copter.current_loc;
    target.set_alt_cm(takeoff_alt_cm, Location::AltFrame::ABOVE_HOME);
    int32_t origin_alt_cm;
    if (!target.get_alt_cm(Location::AltFrame::ABOVE_ORIGIN, origin_alt_cm) ||
        origin_alt_cm <= copter.inertial_nav.get_position_z_up_cm()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "TGUI takeoff: target must be above vehicle");
        return false;
    }
    _launch_target_cm = copter.inertial_nav.get_position_neu_cm();
    _launch_target_cm.z = origin_alt_cm;
    _stream.reset();
    _reference_loaded = false;
    _paused = false;
    auto_yaw.set_mode(AutoYaw::Mode::HOLD);
    pos_control->init_xy_controller();
    pos_control->init_z_controller();
    auto_takeoff.start(origin_alt_cm, false);
    _launch_stage = LaunchStage::TAKEOFF;
    return true;
}

void ModeTiltGuided::launch_hold_run()
{
    Vector2p pxy{_launch_target_cm.x, _launch_target_cm.y};
    Vector2f vxy, axy;
    float pz = _launch_target_cm.z, vz = 0.0f;
    pos_control->input_pos_vel_accel_xy(pxy, vxy, axy, true);
    pos_control->input_pos_vel_accel_z(pz, vz, 0.0f, true);
    pos_control->update_xy_controller();
    pos_control->update_z_controller();
    attitude_control->input_thrust_vector_rate_heading(pos_control->get_thrust_vector(), 0.0f);
}

bool ModeTiltGuided::receive(const mavlink_oact_trajectory_full_t &packet)
{
    // Require a new setpoint after takeoff completes or after entering in flight.
    if ((_launch_stage != LaunchStage::HOVER && _launch_stage != LaunchStage::AIRBORNE) ||
        is_disarmed_or_landed()) {
        return false;
    }
    return _stream.accept(TiltGuided::Reference::decode(packet), AP_HAL::millis());
}

bool ModeTiltGuided::pause()
{
    if (_launch_stage != LaunchStage::AIRBORNE) {
        return false;
    }
    _paused = true;
    return true;
}

bool ModeTiltGuided::resume()
{
    if (_launch_stage != LaunchStage::AIRBORNE) {
        return false;
    }
    _paused = false;
    _stream.invalidate();
    return true;
}

void ModeTiltGuided::hold_run()
{
    Vector2f velocity, acceleration;
    float vz = 0;
    pos_control->input_vel_accel_xy(velocity, acceleration, false);
    pos_control->input_vel_accel_z(vz, 0, false);
    pos_control->update_xy_controller();
    pos_control->update_z_controller();
    attitude_control->input_thrust_vector_rate_heading(pos_control->get_thrust_vector(), 0);
}

bool ModeTiltGuided::tracking_run()
{
    const auto &reference = _stream.reference();
    if (!_reference_loaded || _consumed_stamp != reference.time_usec) {
        if (!reference.neu_cm(_position_cm, _velocity_cms, _accel_cmss)) {
            return false;
        }
        _consumed_stamp = reference.time_usec;
        _reference_loaded = true;
    }
    Vector2p pxy{_position_cm.x, _position_cm.y};
    Vector2f vxy{_velocity_cms.x, _velocity_cms.y};
    // Use native jerk/speed/acceleration shaping, including limit feedback.
    // Like Guided PVA, advance the mutable reference between packets through
    // the native input API. The received 24D cache remains immutable.
    pos_control->input_pos_vel_accel_xy(pxy, vxy, _accel_cmss.xy(), true);
    pos_control->input_pos_vel_accel_z(_position_cm.z, _velocity_cms.z, _accel_cmss.z, true);
    _position_cm.x = pxy.x;
    _position_cm.y = pxy.y;
    _velocity_cms.x = vxy.x;
    _velocity_cms.y = vxy.y;
    pos_control->update_xy_controller();
    pos_control->update_z_controller();
    coordinate_attitude();
    return true;
}

bool ModeTiltGuided::timeout_recover()
{
#if MODE_BRAKE_ENABLED == ENABLED
    // Use native braking without requesting a pilot throttle input.
    if (copter.position_ok() && copter.ekf_alt_ok() &&
        copter.set_mode(Number::BRAKE, ModeReason::FAILSAFE)) {
        return true;
    }
#endif
    // Preserve the reference mode's health/RC checks for manual fallback.
    if (!copter.failsafe.radio && rc().has_valid_input() &&
        (copter.ekf_alt_ok() || copter.inertial_nav.get_filter_status().flags.attitude) &&
        copter.set_mode(Number::ALT_HOLD, ModeReason::FAILSAFE)) {
        return true;
    }
    copter.set_mode_land_with_pause(ModeReason::FAILSAFE);
    return copter.flightmode->mode_number() != Number::TILT_GUIDED;
}

void ModeTiltGuided::coordinate_attitude()
{
    Matrix3f previous;
    attitude_control->get_attitude_target_quat().rotation_matrix(previous);
    const Vector3f previous_x{previous.a.x, previous.b.x, previous.c.x};
    const Vector3f thrust = pos_control->get_thrust_vector();
    TiltGuided::Geometry result;
    if (!TiltGuided::coordinate(_stream.reference().head, thrust, previous_x, result)) {
        // Preserve the reference mode's LAND fallback for invalid thrust.
        copter.set_mode_land_with_pause(ModeReason::FAILSAFE);
        return;
    }

    // The body and rotor axes coincide on a fixed multirotor.
    attitude_control->input_quaternion(result.body_target, Vector3f{});
    const uint32_t now = AP_HAL::millis();
    if (now - _last_log_ms >= 20U) {
        _last_log_ms = now;
        // Preserve the reference log layouts. Tilt is zero and M coincides with B.
        AP::logger().Write("TGHD", "TimeUS,Raw,Lim,Act,Err,HX,HY,HZ,TX,TY,TZ,Flags", "QffffffffffB",
            AP_HAL::micros64(), 0.0f, 0.0f, 0.0f,
            result.head_error_deg, result.executable_head.x, result.executable_head.y,
            result.executable_head.z, thrust.x, thrust.y, thrust.z, result.flags);
        Quaternion body_actual;
        ahrs.get_quat_body_to_ned(body_actual);
        const Quaternion &body = result.body_target;
        AP::logger().Write("TGQ", "TimeUS,Alpha,M0,M1,M2,M3,B0,B1,B2,B3,A0,A1,A2,A3", "Qfffffffffffff",
            AP_HAL::micros64(), 0.0f, body.q1, body.q2, body.q3, body.q4,
            body.q1, body.q2, body.q3, body.q4, body_actual.q1, body_actual.q2,
            body_actual.q3, body_actual.q4);
        Vector3f p, v, a;
        if (_stream.reference().neu_cm(p, v, a)) {
            AP::logger().Write("TGTP", "TimeUS,PX,PY,PZ,VX,VY,VZ,AX,AY,AZ", "Qfffffffff",
                AP_HAL::micros64(), p.x, p.y, p.z, v.x, v.y, v.z, a.x, a.y, a.z);
        }
    }
}

void ModeTiltGuided::run()
{
    const uint32_t launch_now = AP_HAL::millis();
    if (launch_now - _last_launch_log_ms >= 20U) {
        _last_launch_log_ms = launch_now;
        AP::logger().Write("TGTK", "TimeUS,Stage,Z,TZ", "QBff", AP_HAL::micros64(),
            uint8_t(_launch_stage), copter.inertial_nav.get_position_z_up_cm(), _launch_target_cm.z);
    }
    // The companion establishes hover stability before it starts the stream.
    if (_launch_stage == LaunchStage::TAKEOFF) {
        if (!motors->armed() || !copter.ap.auto_armed) {
            _launch_stage = LaunchStage::GROUND;
            _stream.reset();
            make_safe_ground_handling();
            return;
        }
        auto_takeoff.run();
        if (auto_takeoff.complete && !copter.ap.land_complete) {
            _stream.invalidate(); // discard cached commands, preserve sender ordering
            _reference_loaded = false;
            _launch_stage = LaunchStage::HOVER;
        }
        return;
    }
    if (is_disarmed_or_landed()) {
        if (_launch_stage != LaunchStage::GROUND) {
            _launch_stage = LaunchStage::GROUND;
            _stream.reset();
            _reference_loaded = false;
        }
        make_safe_ground_handling();
        return;
    }
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    if (_launch_stage == LaunchStage::GROUND) {
        hold_run(); // never use cached OACT to launch a ground session
        return;
    }
    const float timeout_s = copter.g.tilt_guided_timeout.get();
    const uint32_t timeout_ms = uint32_t((std::isfinite(timeout_s) ? constrain_float(timeout_s, 0.1f, 5.0f) : 0.5f)*1000);
    const uint32_t now = AP_HAL::millis();
    const TiltGuided::Phase phase = _stream.phase(now, timeout_ms, _paused);
    if (now - _last_state_log_ms >= 20U) {
        _last_state_log_ms = now;
        AP::logger().Write("TGST", "TimeUS,State,Age", "QBI", AP_HAL::micros64(), uint8_t(phase),
            _stream.valid() ? _stream.age_ms(now) : UINT32_MAX);
    }
    if (phase == TiltGuided::Phase::TRACKING) {
        _launch_stage = LaunchStage::AIRBORNE;
        if (tracking_run()) {
            return;
        }
        // A finite SI value can overflow cm arithmetic. Never feed it to PID.
        _stream.invalidate();
        if (timeout_recover()) {
            return;
        }
    } else if (phase == TiltGuided::Phase::EXPIRED && timeout_recover()) {
        return;
    }
    if (_launch_stage == LaunchStage::HOVER) {
        launch_hold_run();
    } else {
        hold_run();
    }
}
#endif
