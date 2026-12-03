-- NOTE: IOC must add $(URROBOT)/urRobotApp/src/lua to LUA_SCRIPT_PATH
epics = require("epics")

function get_wp_info(args)
    local wp_type = epics.get(string.format("%sPath%d:%d:Type", args.prefix, args.N, args.k))
    wp_type = (wp_type == 0.0) and "L" or "J"
    local wp_num = epics.get(string.format("%sPath%d:%d:Number", args.prefix, args.N, args.k))
    if wp_num > 0 then
        local override_action_num = epics.get(string.format("%sPath%d:%d:ActionOverride", args.prefix, args.N, args.k))
        local action_desc
        if override_action_num == 0 then
            action_desc = epics.get(string.format("%sWaypoint%s:%d:ActionDesc", args.prefix, wp_type, wp_num))
        else
            action_desc = epics.get(string.format("%sActionSseq%d.DESC", args.prefix, override_action_num))
        end
        epics.put(string.format("%sPath%d:%d:ActionDesc", args.prefix, args.N, args.k), action_desc)

        local wp_pv = string.format("%sWaypoint%s:%d", args.prefix, wp_type, wp_num)
        local reached_inp_pv = string.format("%sPath%d:%d:Reached.INP",args.prefix,args.N,args.k)
        local wp_reached_pv = string.format("%s:Reached CP",wp_pv)
        epics.put(reached_inp_pv, wp_reached_pv) -- set link to Waypoint:Reached PV
        return epics.get(wp_pv)
    else
        epics.put(string.format("%sPath%d:%d:ActionDesc", args.prefix, args.N, args.k), "")
        return ""
    end
end
