-- EKF3: GPS position outside the dock; local LiDAR pose inside it.
-- RC auxiliary function 307 is reserved as a renewable request from the docking executor.
local aux = 307
local last_switch = rc:get_aux_cached(aux)
local lease, last_good, good_since, gps_since
local last_report = millis()
local function update()
    local now = millis()
    local switch = rc:get_aux_cached(aux)
    if switch ~= last_switch then
        last_switch = switch
        if switch == 1 or switch == 2 then lease = now else lease = nil end
    end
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
    local dock = lease and (now-lease):tofloat() < 3000 and (vehicle_mode == 15 or (station_drive and not station_charge)) and arming:is_armed()
    local active = ahrs:get_posvelyaw_source_set()
    local has_lio = visual_odom:healthy()
    if has_lio then
        good_since = good_since or now
        last_good = now
    elseif not last_good or (now-last_good):tofloat() > 700 then
        good_since = nil
    end
    local ready = good_since and (now-good_since):tofloat() >= 2000
    local gps_ok = gps:status(gps:primary_sensor()) >= 3
    if gps_ok then gps_since = gps_since or now else gps_since = nil end
    -- A brief GPS reacquisition must not immediately switch an active LiDAR-only filter.
    local gps_ready = gps_since and (now-gps_since):tofloat() >= 2000
    local target = 0 -- set 1: original GPS profile
    if dock and (ready or active == 1) then
        target = 1 -- stay on the external-only profile until the docking lease ends
    elseif ready then
        target = gps_ready and 2 or 1
    end
    if active ~= target then
        ahrs:set_posvelyaw_source_set(target)
        active = ahrs:get_posvelyaw_source_set()
        gcs:send_text(6, string.format("FAST-LIO EKF source set %d",active+1))
    end
    if (now-last_report):tofloat() >= 500 then
        gcs:send_named_float("LIO_SET",active+1)
        gcs:send_named_float("LIO_DOCK",(dock and ready and active == 1) and 1 or 0)
        last_report = now
    end
    return update, 100
end
return update, 100
