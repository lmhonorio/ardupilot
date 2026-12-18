--@param control_output integer - CONTROLE MODE 4
--| '1' # Roll
--| '2' # Pitch
--| '3' # Throttle
--| '4' # Yaw
--| '5' # Lateral
--| '6' # MainSail
--| '7' # WingSail
--| '8' # Walking_Height
--@return number|nil
-- External modules.
-- Cube SD card: /APM/scripts/modules. SITL (cwd = Rover): ./scripts/modules.
-- /scripts/modules is not a valid path, so require() never finds pid.lua / functions.lua.
package.path = package.path .. ';/APM/scripts/modules/?.lua;./scripts/modules/?.lua'
local PID = require("pid")
local funcs = require("functions")
-------------------------------------------------------------------------------
------------------------- GLOBAL SCOPE DEFINITIONS ----------------------------
-------------------------------------------------------------------------------
-- Channel control variables
local THROTTLE_CONTROL_OUTPUT_CHANNEL = 3
local CONTROL_OUTPUT_YAW = 4
local MAX_CHANNEL_OUTPUT = 1950
local MIN_CHANNEL_OUTPUT = 1050
local PWM_RANGE = 450
-- Vehicle type control
local VEHICLE_TYPE = param:get('SCR_USER5')
-- TRIM values
local PWM_TRIM_VALUE = tonumber(param:get('SERVO1_TRIM')) or 0
local RC1_TRIM_VALUE = param:get('RC1_TRIM')
local RC3_TRIM_VALUE = param:get('RC3_TRIM')
-- Signal smoothing logic
local last_manual_throttle = 0
local throttle_accel_rate_thresh = 0.5
local throttle_accel_rate = 0.5
local last_manual_steering = 0
local steering_accel_rate_thresh = 0.6
local steering_accel_rate = 0.6
-- Yaw alignment logic
local UPDATE_PERIOD_MS = 200
local UPDATE_DT = UPDATE_PERIOD_MS / 1000.0
local YAW_THRESH_RAD = math.rad(2)
local YAW_DEADBAND = 0.02
local YAW_ALIGN_TIMEOUT_MS = 15000
-- Params: p_gain, i_gain, d_gain, i_max, pid_max
local steering_steady_pid = PID:new(3.5, 8, 0, 1, 0.95)
local yaw_target_rad = nil
local yaw_align_steps = 0

local last_nav_idx = nil

local radio_type = 0

-- Severity for logging in GCS
MAV_SEVERITY = { EMERGENCY = 0, ALERT = 1, CRITICAL = 2, ERROR = 3, WARNING = 4, NOTICE = 5, INFO = 6, DEBUG = 7 }
-- Rover driving modes
DRIVING_MODES = { MANUAL = 0, ACRO = 1, STEERING = 3, HOLD = 4, AUTO = 10, RTL = 11, GUIDED = 15 }
-- Mission states dictionary
MISSION_STATE = { IDLE = 0, RUNNING = 1, FINISHED = 2 }

-------------------------------------------------------------------------------
------------------------- LOW LEVEL ACTION FUNCTIONS --------------------------
-------------------------------------------------------------------------------
--[[
Control allocation
This function is responsible for the PWM signal allocation of the vehicle.
It receives the throttle (t) and steering (s) values and calculates the PWM values for the motors.
The function also takes into account the trim values for the PWM outputs.
-- @param t number - Throttle command from -1.0 to 1.0
-- @param s number - Steering command from -1.0 to 1.0
--]]
local GUIDED_PERIOD_MS = 20
local PWM_RISE_US_S, PWM_FALL_US_S = 450, 900
local last_left, last_right = PWM_TRIM_VALUE, PWM_TRIM_VALUE
local guided_tick = nil

local function rampMotor(previous, target, dt)
  local old = previous - PWM_TRIM_VALUE
  local wanted = target - PWM_TRIM_VALUE
  -- Cross neutral before accelerating a wheel in the opposite direction.
  if old * wanted < 0 then target = PWM_TRIM_VALUE end
  local rate = math.abs(target - PWM_TRIM_VALUE) > math.abs(old) and PWM_RISE_US_S or PWM_FALL_US_S
  local step = rate * dt
  return previous + math.max(-step, math.min(step, target - previous))
end

local function applyControlAllocation(t, s, dt)
  -- We assign the PWM values to the motors, which are opposite in sign for each diagonal pair
  -- MOTOR SCHEMATIC IN ROVER FRAME
  -- 1 - 0     ^
  --   |       | Rover forward direction
  -- 2 - 3
  -- Setting the PWM outputs based on the control allocation directions
  -- left for motors in the left side (1 and 2), right for the ones on the right side (0 and 3)
  local pwm_aloc_l, pwm_aloc_r = funcs:allocateRightAndLeftPwmShare(t, s, PWM_RANGE)
  local pwm_l = funcs:mapMaxMin(PWM_TRIM_VALUE + pwm_aloc_l, MIN_CHANNEL_OUTPUT, MAX_CHANNEL_OUTPUT)
  local pwm_r = funcs:mapMaxMin(PWM_TRIM_VALUE - pwm_aloc_r, MIN_CHANNEL_OUTPUT, MAX_CHANNEL_OUTPUT)
  if dt and (t ~= 0 or s ~= 0) then
    pwm_l = rampMotor(last_left, pwm_l, dt)
    pwm_r = rampMotor(last_right, pwm_r, dt)
  end
  last_left, last_right = pwm_l, pwm_r
  pwm_l, pwm_r = math.floor(pwm_l + 0.5), math.floor(pwm_r + 0.5)
  SRV_Channels:set_output_pwm_chan_timeout(0, pwm_r, 300)
  SRV_Channels:set_output_pwm_chan_timeout(1, pwm_l, 300)
  SRV_Channels:set_output_pwm_chan_timeout(2, pwm_l, 300)
  SRV_Channels:set_output_pwm_chan_timeout(3, pwm_r, 300)
end

-------------------------------------------------------------------------------
--------------------- YAW CONTROL VIA MAV_CMD_NAV_WAYPOINT --------------------
-------------------------------------------------------------------------------
--[[
Reset the yaw control state
--]]
local function resetYawControlState()
  yaw_target_rad = nil
  yaw_align_steps = 0
  steering_steady_pid:resetInternalState()
end

--[[
Decode yaw from waypoint z (altitude) field
Encoding:
  -1: pass-through waypoint
  Any other value: align yaw to the angle informed in the waypoint altitude
-- @param angle_from_alt number
-- @return number|nil, bool
--]]
local function decodeYawFromWaypointZ(angle_from_alt)
  if angle_from_alt == nil or funcs:isNan(angle_from_alt) then
    return nil, false
  end

  if angle_from_alt == -1 then
    return nil, true
  end

  return funcs:mapTo360(angle_from_alt), false
end

-- The companion accepts GUIDED_ENABLE or NAV_SCRIPT_TIME(command=42, timeout=0)
-- as the mission handoff. Neither command authorizes a Lua yaw maneuver.
local function dockingHandoff(item)
  return item:command() == 92 or
         (item:command() == 42702 and item:param1() == 42 and item:param2() == 0)
end

local function triggerYawControlOnReachedWaypoint(idx)
  local reached_idx = last_nav_idx
  last_nav_idx = idx
  -- An initial sample, HOME, a rewind, or resuming AUTO is not a waypoint arrival.
  if not reached_idx or reached_idx == 0 or not idx or idx <= reached_idx then
    return false
  end

  local next_item = mission:get_item(idx)
  local item = mission:get_item(reached_idx)
  if not next_item or dockingHandoff(next_item) or
     mission:get_current_nav_id() ~= next_item:command() or
     not item or item:command() ~= 16 or mission:get_prev_nav_cmd_id() ~= 16 then
    return false
  end
  local yaw_target_deg, is_pass_through = decodeYawFromWaypointZ(item:z())
  if is_pass_through or yaw_target_deg == nil then
    return false
  end

  -- A radio/mode or mission change may have happened while reading the items.
  if vehicle:get_mode() ~= DRIVING_MODES.AUTO or mission:state() ~= MISSION_STATE.RUNNING
      or mission:get_current_nav_index() ~= idx or mission:get_current_nav_id() ~= next_item:command() then
    return false
  end
  if not vehicle:set_mode(DRIVING_MODES.STEERING) then
    return false
  end
  yaw_target_rad = math.rad(yaw_target_deg)
  yaw_align_steps = 0
  steering_steady_pid:resetInternalState()
  applyControlAllocation(0, 0)
  return true
end

-------------------------------------------------------------------------------
------------------------- HIGH LEVEL CONTROL FUNCTIONS ------------------------
-------------------------------------------------------------------------------
--[[
Control the actions while not armed
--]]
local function notArmed()
  SRV_Channels:set_output_pwm_chan_timeout(0, PWM_TRIM_VALUE, 3000)
  SRV_Channels:set_output_pwm_chan_timeout(1, PWM_TRIM_VALUE, 3000)
  SRV_Channels:set_output_pwm_chan_timeout(2, PWM_TRIM_VALUE, 3000)
  SRV_Channels:set_output_pwm_chan_timeout(3, PWM_TRIM_VALUE, 3000)
end

--[[
Perform vehicle control in Manual mode
--]]
local function applyPWMManualMode()
  local rc3_pwm = rc:get_pwm(3)
  local rc1_pwm = rc:get_pwm(1)
  local raw_throttle = 0

  -- Compares the diff from the last manual signals to the maximum rate we are accepting
  -- Make the actual command be a rate from the last to the required command if necessary
  local raw_steering = (rc1_pwm - RC1_TRIM_VALUE) / 450
  local steering = funcs:applyAbsSmoothing(raw_steering, last_manual_steering, steering_accel_rate_thresh,
    steering_accel_rate)
  last_manual_steering = steering
  if radio_type == 1 then
    raw_throttle = (rc3_pwm - RC3_TRIM_VALUE) / 450
  else
    raw_throttle = (RC3_TRIM_VALUE - rc3_pwm) / 450
  end
  local throttle = funcs:applyAbsSmoothing(raw_throttle, last_manual_throttle, throttle_accel_rate_thresh,
    throttle_accel_rate)
  last_manual_throttle = throttle

  applyControlAllocation(throttle, steering)
end

--[[
Perform vehicle control in Steering mode
--]]
local function applyPWMSteeringMode()
  -- If the pilot or failsafe switched modes, stop pursuing yaw alignment
  if vehicle:get_mode() ~= DRIVING_MODES.STEERING then
    steering_steady_pid:resetInternalState()
    return
  end

  -- Timeout safety
  yaw_align_steps = yaw_align_steps + 1
  local yaw_align_max_steps = math.floor(YAW_ALIGN_TIMEOUT_MS / UPDATE_PERIOD_MS)
  if yaw_align_steps > yaw_align_max_steps then
    applyControlAllocation(0, 0)
    steering_steady_pid:resetInternalState()
    vehicle:set_mode(DRIVING_MODES.AUTO)
    return
  end

  -- Current yaw from AHRS (rad) and error to target
  local err = funcs:yawErrorRad(ahrs:get_yaw(), yaw_target_rad)

  -- Check if we reached the target yaw
  if math.abs(err) <= YAW_THRESH_RAD then
    applyControlAllocation(0, 0)
    steering_steady_pid:resetInternalState()
    -- Set HOLD mode so the vehicle stops for the external ROS photo routine
    vehicle:set_mode(DRIVING_MODES.HOLD)
    return
  end

  -- Rotate in place with pid output
  local s_out = steering_steady_pid:compute(err, UPDATE_DT)
  if math.abs(s_out) < YAW_DEADBAND then
    s_out = 0
  end
  applyControlAllocation(0, s_out)
end

--[[
Perform vehicle control in Auto mode
--]]
local function applyPWMAutoMode()
  local idx = mission:get_current_nav_index()

  -- Controls end of mission
  local mission_state = mission:state()
  if mission_state == MISSION_STATE.FINISHED then
    last_nav_idx = nil
    applyControlAllocation(0, 0)
    vehicle:set_mode(DRIVING_MODES.MANUAL)
    return
  end

  if mission_state == MISSION_STATE.RUNNING then
    if triggerYawControlOnReachedWaypoint(idx) then return end
  else
    last_nav_idx = nil
  end

  -- Acquiring throttle and steering from internal control output
  -- The throttle sign is preserved so MAV_CMD_DO_SET_REVERSE can be handled natively by ArduRover.
  local throttle = tonumber(vehicle:get_control_output(THROTTLE_CONTROL_OUTPUT_CHANNEL)) or 0
  local steering = tonumber(vehicle:get_control_output(CONTROL_OUTPUT_YAW)) or 0
  applyControlAllocation(throttle, steering)
end

-------------------------------------------------------------------------------
-------------------------------- MAIN LOOP ------------------------------------
-------------------------------------------------------------------------------
--[[
Main update function for the rover control allocation script
--]]
local function update()
  -- Safety check for vehicle type
  if not (VEHICLE_TYPE == 2) then
    gcs:send_text(MAV_SEVERITY.WARNING, string.format("Not ROVER, exiting LUA script."))
    return
  end
  -- Getting SCR_USER params to PID values
  -- local p, i, d = param:get('SCR_USER2') / 1000, param:get('SCR_USER3') / 1000, param:get('SCR_USER4') / 1000
  -- steering_steady_pid:setGains(p, i, d)

  -- Getting radio type
  radio_type = param:get('RC3_REVERSED') or 0

  -- Run not armed routine to guarantee trim values
  if not arming:is_armed() then
    guided_tick = nil
    last_left, last_right = PWM_TRIM_VALUE, PWM_TRIM_VALUE
    resetYawControlState()
    last_nav_idx = nil
    notArmed()
    return update, 2000
  end

  -- Run control output allocation based on the current driving mode
  local vehicle_mode = vehicle:get_mode()
  -- 716 distinguishes a station item from legacy NAV_SCRIPT_TIME scripts.
  local station_drive = vehicle_mode == 17 or (vehicle_mode == 8 and param:get("ST_ENABLE") == 1)
  local station_charge = vehicle_mode == 18
  if vehicle_mode == 10 and param:get("ST_ENABLE") == 1 then
    local id, action, _, protocol = vehicle:nav_script_time()
    if id and protocol == 716 then
      station_drive = action == 42 or action == 43
      station_charge = not station_drive
    end
  end
  if station_charge then
    guided_tick = nil
    applyControlAllocation(0, 0)
    return update, GUIDED_PERIOD_MS
  elseif station_drive then
    vehicle_mode = DRIVING_MODES.GUIDED
  end
  if vehicle_mode ~= DRIVING_MODES.AUTO then last_nav_idx = nil end
  if yaw_target_rad and vehicle_mode ~= DRIVING_MODES.STEERING then resetYawControlState() end
  if vehicle_mode ~= DRIVING_MODES.GUIDED then guided_tick = nil end
  if vehicle_mode == DRIVING_MODES.MANUAL then
    applyPWMManualMode()
    return update, 200
  elseif vehicle_mode == DRIVING_MODES.STEERING then
    -- Only run the yaw maneuver for a mode change requested by this script.
    if yaw_target_rad then applyPWMSteeringMode() end
    return update, 200
  elseif vehicle_mode == DRIVING_MODES.AUTO then
    applyPWMAutoMode()
    return update, 200
  elseif vehicle_mode == DRIVING_MODES.GUIDED then
    local now = millis()
    local dt_ms = guided_tick and (now - guided_tick):tofloat() or GUIDED_PERIOD_MS
    guided_tick = now
    if SRV_Channels:get_emergency_stop() then
      applyControlAllocation(0, 0)
    else
      local throttle = tonumber(vehicle:get_control_output(THROTTLE_CONTROL_OUTPUT_CHANNEL)) or 0
      local steering = tonumber(vehicle:get_control_output(CONTROL_OUTPUT_YAW)) or 0
      applyControlAllocation(throttle, steering, math.min(dt_ms, 2 * GUIDED_PERIOD_MS) / 1000)
    end
    return update, GUIDED_PERIOD_MS
  elseif vehicle_mode == DRIVING_MODES.HOLD then
    -- Make the vehicle stop
    applyControlAllocation(0, 0)
    return update, 200
  end
end

return update, 3000 -- run immediately before starting to reschedule
-------------------------------------------------------------------------------