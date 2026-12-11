-- From the repository root: lua Rover/tests/test_cube_docking_mode.lua
package.path = 'Rover/scripts/modules/?.lua;' .. package.path

local mode, idx, state, prev_cmd, current_cmd
local items, requests
param = {get = function(_, k) return k == 'SCR_USER5' and 2 or 1500 end}
arming = {is_armed = function() return true end}
SRV_Channels = {set_output_pwm_chan_timeout = function() end}
vehicle = {
  get_mode = function() return mode end,
  get_control_output = function() return 0 end,
  set_mode = function(_, value)
    requests[#requests + 1] = value
    mode = value
    return true
  end,
}
mission = {
  get_current_nav_index = function() return idx end,
  get_item = function(_, i) return items[i] end,
  get_current_nav_id = function() return current_cmd end,
  get_prev_nav_cmd_id = function() return prev_cmd end,
  state = function() return state end,
}

local function item(command, p1, p2)
  return {command = function() return command end, param1 = function() return p1 end,
          param2 = function() return p2 end, z = function() return 90 end}
end

local function start(plan, first)
  items, requests = plan, {}
  idx, mode, state, prev_cmd, current_cmd = first, 10, 1, 0, plan[first]:command()
  local tick = dofile('Rover/companion/cube/rover-controlallocation.lua')
  tick()
  return function(next_idx, reported)
    prev_cmd, idx = current_cmd, next_idx
    current_cmd = reported or items[idx]:command()
    tick()
  end
end

local wp, camera, guided, script_dock = item(16), item(2500), item(92, 1), item(42702, 42, 0)
for _, handoff in ipairs({guided, script_dock}) do
  -- ArduPilot exposes HOME as a waypoint and video capture as a DO item.
  local tick = start({[0]=wp, camera, handoff}, 0)
  tick(2)
  tick(2)
  assert(#requests == 0 and mode == 10)

  tick = start({wp, camera, handoff}, 1)
  tick(3)
  assert(#requests == 0 and mode == 10)
end

local tick = start({wp, wp, wp}, 1)
mode = 4
tick(1)
mode = 10
tick(2)  -- resuming AUTO at another index is not arrival at the previous waypoint
assert(#requests == 0)
tick(3)
assert(#requests == 1 and requests[1] == 3)  -- genuine waypoint alignment

tick = start({wp, wp}, 1)
tick(2, 92)  -- mission item and active command disagree while the mission changes
assert(#requests == 0)
tick = start({wp, wp}, 1)
state = 0
tick(2)
assert(#requests == 0)
tick = start({wp, wp}, 2)
tick(1)
assert(#requests == 0)
print('OK: handoff, HOME, resume, command mismatch, stopped mission, rewind and ordinary waypoint')
