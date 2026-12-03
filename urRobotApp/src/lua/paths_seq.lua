--[[
paths_seq.lua: path execution state machines

A path is an ordered list of up to KMAX entries. Each entry refers to a
stored waypoint (WaypointJ or WaypointL) and can override its action.
Writing 1 to $(P)Path<N>:Go runs the enabled entries of path N in order.

This file creates one seq program for each path. load_paths.lua runs it once
with luaRunFile(), which supplies the macros P, NPATHS, KMAX and CTRL_PORT as
Lua globals.

SEQ LIBRARY (lua module, luaApp/src/libs/seq.lua)
    prog:state(name, def) defines a state with an optional entry function and
    a list of seq.when(cond){action=f, next="state"} transitions. On each
    cycle, the transitions of the current state are evaluated in order, and
    the first true one fires. Transition order is therefore priority.
    seq.delay(s) is true after s seconds in the current state. entry,
    condition and action functions run in pcall(): an error is printed and the
    program continues.

    All programs of one Lua state run as coroutines in one thread, started
    after iocInit. Only one program runs at a time, so the shared variable
    active_path needs no lock.

MOTION COMPLETION
    The RTDEControl driver increments MOTION_DONE_COUNT each time a motion
    task ends (motion and action done, stop, or safety event). A move is done
    when the counter differs from the value read before the move. A counter
    cannot miss a short move, as the 0/1 flag ASYNC_MOVE_DONE can. That flag
    is only used to see that the driver accepted a move.
--]]

local epics = require("epics")
local asyn = require("asyn")
local seq = require("seq")

-- Macros arrive as strings
local NPATHS = math.floor(tonumber(NPATHS))
local KMAX = math.floor(tonumber(KMAX))

-- PVs shared by all paths
-- stop_path: set to 1 by the Control:Stop chain (and by this file on a safety
-- event). All paths stop when it is 1. A path sets it to 0 when it starts.
local stop_path_pv       = epics.pv(P .. "Control:stop_path")
-- SafetyStatusBits == 1 is the only normal safety state
local safety_pv          = epics.pv(P .. "Receive:SafetyStatusBits")
-- The sync records copy measured positions back into the command targets
-- after each move. They are disabled while a path runs, so that the commands
-- are not changed between waypoints.
local sync_joint_disa_pv = epics.pv(P .. "Control:sync_joint_cmd.DISA")
local sync_pose_disa_pv  = epics.pv(P .. "Control:sync_pose_cmd.DISA")

-- Number of the path that runs now, or nil. Only one path can run at a time,
-- because the driver accepts only one motion at a time and all paths share
-- stop_path and the sync records. All programs run in one thread (see above),
-- so this needs no lock.
local active_path = nil

-- Create the seq program for path N
local function make_path_program(N)
    local go_pv = epics.pv(P .. "Path" .. N .. ":Go")

    -- Index (1..KMAX) of the path entry being processed
    local wp_idx = 0
    -- MOTION_DONE_COUNT read just before the move of the current entry
    local count_before = 0
    -- ActionOpt value of the waypoint before the override was applied
    local wp_action_original = 0
    -- nil if configure_move started the move, otherwise the failure reason
    local start_error = nil

    -- PV objects and data for the current entry. Filled in configure_move.
    -- action_override is 0 until an override is actually applied, so that the
    -- restore below only runs if there is something to restore.
    local wp = {}

    -- Put the waypoint's original ActionOpt back after an override.
    -- ActionOpt cannot be written directly from Lua (it causes a mutex error,
    -- see path_waypoint.db), so the value goes through the record
    -- Path<N>:<K>:action_opt_val and the seq record Path<N>:<K>:set_action_opt.
    -- LNK0 of the seq record is set at run time, because the target waypoint
    -- depends on the entry.
    local function restore_action_override()
        if wp.action_override ~= 0 then
            wp.action_opt_val.VAL = wp_action_original
            wp.set_action_opt.LNK0 = wp.action_opt.name .. " PP"
            wp.set_action_opt.PROC = 1
        end
    end

    -- Refuse a Go request. Only reset Go. Do not touch the shared sync
    -- records, because another path can be running.
    local function reject_go(msg)
        print(msg)
        go_pv.VAL = 0
    end

    -- End the path: free the path lock, reset Go and enable the sync records
    -- again. active_path is cleared first, so that a failed PV write below
    -- cannot leave the lock set.
    local function finish_path(msg)
        active_path = nil
        print(msg)
        go_pv.VAL = 0
        sync_joint_disa_pv.VAL = 0
        sync_pose_disa_pv.VAL = 0
    end

    -- End the path while an entry is in progress: also clear the entry's Busy
    -- flag and undo its action override.
    local function abort_waypoint(msg)
        if wp.busy then
            wp.busy.VAL = 0
        end
        restore_action_override()
        finish_path(msg)
    end

    -- poll = 0.01 s: the scheduler sleeps 10 ms when no transition fires
    local prog = seq.program("path" .. N, { poll = 0.01 })

    -- idle (start state): wait for Path<N>:Go = 1.
    -- The first two transitions refuse Go. They must come before the start
    -- transition, because the first true transition wins.
    prog:state("idle", {
        -- Another path runs
        seq.when(function() return go_pv.VAL == 1 and active_path ~= nil end) {
            action = function()
                reject_go("Path " .. N .. " not started (path " .. active_path .. " is running)")
            end,
            next = "idle",
        },

        -- Safety state is not normal
        seq.when(function() return go_pv.VAL == 1 and safety_pv.VAL ~= 1 end) {
            action = function() reject_go("Path " .. N .. " not started (safety)") end,
            next = "idle",
        },

        -- Start the path: take the path lock, disable the sync records, clear
        -- a stop from before and begin at the first entry.
        seq.when(function() return go_pv.VAL == 1 end) {
            action = function()
                active_path = N
                sync_joint_disa_pv.VAL = 1
                sync_pose_disa_pv.VAL = 1
                stop_path_pv.VAL = 0
                wp_idx = 1
            end,
            next = "check_waypoint",
        },
    })

    -- check_waypoint: decide what to do with entry wp_idx.
    -- This state goes to itself to skip disabled entries. always_enter makes
    -- the entry function run again on each self transition, so the old entry
    -- data is cleared each time.
    prog:state("check_waypoint", {
        options = { always_enter = true },

        entry = function()
            wp = { action_override = 0 }
        end,

        -- Stop was requested (Control:Stop). The driver has already stopped
        -- the robot.
        seq.when(function() return stop_path_pv.VAL == 1 end) {
            action = function() finish_path("Path " .. N .. " stopped") end,
            next = "idle",
        },

        -- Safety event between two entries. The driver counts a safety event
        -- as a completed motion, so wait_motion can come here before the DB
        -- logic has set stop_path. Set it here, so that all paths stop.
        seq.when(function() return safety_pv.VAL ~= 1 end) {
            action = function()
                stop_path_pv.VAL = 1
                finish_path("Path " .. N .. " stopped (safety)")
            end,
            next = "idle",
        },

        -- All entries are done
        seq.when(function() return wp_idx > KMAX end) {
            action = function() finish_path("Path " .. N .. " completed!") end,
            next = "idle",
        },

        -- Entry is enabled and refers to a waypoint (Number > 0): move to it
        seq.when(function()
            local path_wp = P .. "Path" .. N .. ":" .. wp_idx
            local num = epics.get(path_wp .. ":Number")
            if num <= 0 then return false end
            return epics.get(path_wp .. ":Enabled") ~= 0
        end) {
            next = "configure_move",
        },

        -- Otherwise skip the entry. A transition fired, so the scheduler does
        -- not sleep, and the skip takes no poll time.
        seq.when() {
            action = function() wp_idx = wp_idx + 1 end,
            next = "check_waypoint",
        },
    })

    -- configure_move: start the move to the waypoint of entry wp_idx.
    -- All work is in the entry function. If it returns early or raises an
    -- error, start_error is not nil, and the second transition ends the path.
    prog:state("configure_move", {
        entry = function()
            start_error = "failed to start move"

            -- Check again just before the move. Other programs ran after
            -- check_waypoint, so a stop or safety event can have occurred.
            if stop_path_pv.VAL == 1 then
                start_error = "stopped"
                return
            end
            if safety_pv.VAL ~= 1 then
                stop_path_pv.VAL = 1
                start_error = "stopped (safety)"
                return
            end
            -- A motion from outside the path (e.g. a manual waypoint move)
            -- is in progress. The driver would reject our move, and its
            -- completion would look like ours.
            if asyn.getIntegerParam(CTRL_PORT, "ASYNC_MOVE_DONE") == 0 then
                start_error = "not started (motion already in progress)"
                return
            end

            -- Find the waypoint of this entry.
            -- Type is an mbbo: 0 = Linear (WaypointL), 1 = Joint (WaypointJ).
            local path_wp = P .. "Path" .. N .. ":" .. wp_idx
            local wp_type_val = epics.get(path_wp .. ":Type")
            local wp_type = (wp_type_val == 0.0) and "L" or "J"
            local wp_num = math.floor(epics.get(path_wp .. ":Number"))
            local wp_base = P .. "Waypoint" .. wp_type .. ":" .. wp_num

            local action_override = math.floor(epics.get(path_wp .. ":ActionOverride"))

            wp = {
                action_override = 0,
                action_opt      = epics.pv(wp_base .. ":ActionOpt"),
                action_opt_val  = epics.pv(path_wp .. ":action_opt_val"),
                set_action_opt  = epics.pv(path_wp .. ":set_action_opt"),
                move            = epics.pv(wp_base .. ":move" .. wp_type),
                busy            = epics.pv(path_wp .. ":Busy"),
            }

            -- Temporarily replace the waypoint's action with the override.
            -- Keep the original so that finish_waypoint or abort_waypoint can
            -- restore it. wp.action_override is set only here, after the
            -- original value is read.
            if action_override ~= 0 then
                wp_action_original = math.floor(wp.action_opt.VAL)
                wp.action_override = action_override
                wp.action_opt_val.VAL = action_override
                wp.set_action_opt.LNK0 = wp.action_opt.name .. " PP"
                wp.set_action_opt.PROC = 1
            end

            -- Read the counter BEFORE the move is started, so that no
            -- completion can be missed.
            count_before = asyn.getIntegerParam(CTRL_PORT, "MOTION_DONE_COUNT")
            print("Moving to waypoint " .. wp_base .. "...")
            wp.busy.VAL = 1
            -- Process Waypoint<T>:<num>:move<T>. Its record chain copies the
            -- waypoint into the command targets, sets speed, acceleration,
            -- blend and the waypoint action, and processes Control:moveJ or
            -- Control:moveL. If the waypoint itself is disabled, the chain
            -- stops at move<T>_IfEnabled and no move is requested.
            wp.move.PROC = 1
            start_error = nil
        end,

        seq.when(function() return start_error == nil end) {
            next = "wait_accept",
        },

        seq.when() {
            action = function() abort_waypoint("Path " .. N .. " " .. start_error) end,
            next = "idle",
        },
    })

    -- wait_accept: make sure the driver queued the move.
    -- The driver sets ASYNC_MOVE_DONE to 0 when it accepts a move. If it
    -- rejects the move (target outside safety limits, motion in progress) or
    -- the waypoint is disabled, nothing changes. In that case end the path
    -- after 5 s, instead of after the 300 s motion timeout.
    prog:state("wait_accept", {
        -- The move was accepted and is already complete
        seq.when(function()
            return asyn.getIntegerParam(CTRL_PORT, "MOTION_DONE_COUNT") ~= count_before
        end) {
            next = "finish_waypoint",
        },

        -- The move was accepted and runs
        seq.when(function() return asyn.getIntegerParam(CTRL_PORT, "ASYNC_MOVE_DONE") == 0 end) {
            next = "wait_motion",
        },

        seq.when(function() return stop_path_pv.VAL == 1 end) {
            action = function() abort_waypoint("Path " .. N .. " stopped") end,
            next = "idle",
        },

        seq.when(function() return safety_pv.VAL ~= 1 end) {
            action = function()
                stop_path_pv.VAL = 1
                abort_waypoint("Path " .. N .. " stopped (safety)")
            end,
            next = "idle",
        },

        seq.when(seq.delay(5.0)) {
            action = function() abort_waypoint("Path " .. N .. " move not accepted") end,
            next = "idle",
        },
    })

    -- wait_motion: wait until the motion and its waypoint action are done.
    -- The completion check comes first. The driver also increments the counter
    -- on stop and on a safety event, so those cases come here too, and
    -- check_waypoint then ends the path.
    prog:state("wait_motion", {
        seq.when(function()
            return asyn.getIntegerParam(CTRL_PORT, "MOTION_DONE_COUNT") ~= count_before
        end) {
            next = "finish_waypoint",
        },

        seq.when(function() return stop_path_pv.VAL == 1 end) {
            action = function() abort_waypoint("Path " .. N .. " stopped") end,
            next = "idle",
        },

        seq.when(function() return safety_pv.VAL ~= 1 end) {
            action = function()
                stop_path_pv.VAL = 1
                abort_waypoint("Path " .. N .. " stopped (safety)")
            end,
            next = "idle",
        },

        -- Timer starts when wait_accept moves to this state
        seq.when(seq.delay(300.0)) {
            action = function()
                print("Error: Timeout exceeded waiting for motion to complete")
                abort_waypoint("Path " .. N .. " timed out")
            end,
            next = "idle",
        },
    })

    -- finish_waypoint: the entry is done. Clear Busy, undo the action
    -- override and go to the next entry.
    prog:state("finish_waypoint", {
        entry = function()
            wp.busy.VAL = 0
            restore_action_override()
            wp_idx = wp_idx + 1
        end,

        seq.when() {
            next = "check_waypoint",
        },
    })

    return prog
end

-- Create and register one program for each path. They all run in the one
-- seq scheduler thread of this Lua state.
for n = 1, NPATHS do
    seq.register(make_path_program(n))
end
