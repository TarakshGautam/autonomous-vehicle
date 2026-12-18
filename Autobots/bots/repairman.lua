#include "../lib/common.lua"
--[[
    AutoBots - Repair Man ("Armored Goose") behavior
    bots/repairman.lua

    DEBUGGED COMPLETE VERSION.

    Heavy recovery vehicle. Reads Scout/Drone reports, claims them,
    and applies a status-specific response:

        stuck     -> lift-and-relocate with crane + grabbers
        critical  -> demolish with chainsaw, then call Dump Truck
        destroyed -> skip cutting, call Dump Truck immediately
        damaged   -> ignore

    Cross-script communication is registry-only (common.lua).
    Physics + AI run in tick(dt); UI runs in draw(dt).

    Notes:
    - This file is self-contained and does not require Autobots.Vec3ToString()
      or Report.SetReasons() to exist in common.lua.
    - It remains compatible with the original registry format.
    - Uncertain Teardown APIs are guarded where practical.
]]

local Report = Autobots.Report
local Claim  = Autobots.Claim
local atan2  = math.atan2 or function(y, x) return math.atan(y, x) end

-- Safe prefixes, with fallbacks if common.lua changes.
local REPORT_PREFIX     = Report.PREFIX or "level.autobots.report."
local REPORT_INDEX_KEY  = Report.INDEX_KEY or "level.autobots.reportIndex"

---------------------------------------------------------------------------
-- TUNABLE CONSTANTS
---------------------------------------------------------------------------
local CFG = {
    -- Driving
    forwardSign      = 1,
    steerSign        = -1,
    roamDrive        = 0.45,
    approachDrive    = 0.40,
    reverseDrive     = -0.45,
    maxSpeedRoam     = 4.5,      -- heavy vehicle, slower than Scout
    maxSpeedApproach = 2.8,
    steerFullDeg     = 35,

    -- Pathfinding (throttled, wide clearance for a 9 m vehicle)
    pathInterval     = 1.75,
    pathMinInterval  = 1.0,
    pathMaxDist      = 180.0,
    pathTargetRadius = 3.5,      -- wider than Scout
    pointReachDist   = 2.2,

    -- Obstacle fan (wider clearance)
    rayInterval = 0.20,
    avoidDist   = 6.0,
    slowDist    = 4.5,
    stopDist    = 2.6,
    sideDist    = 2.2,

    -- Stuck / retries
    stuckSpeed  = 0.25,
    stuckTime   = 4.0,
    reverseTime = 1.6,
    maxRetries  = 3,

    -- Approach / working distance
    standoff       = 5.5,        -- park ~5-6 m from target
    arriveDist     = 7.0,
    arriveMaxSpeed = 1.2,

    -- Report polling
    scanInterval = 1.5,
    scanRadius   = 180.0,

    -- Claims
    claimTTL   = 90.0,           -- long: crane work takes time
    claimRenew = 8.0,

    -- Safety
    flipUpDot = 0.2,
    flipTime  = 6.0,

    -- Crane joint targets (degrees)
    craneRest    = { yaw = 0,  p1 =  55, p2 = -85 },
    craneReady   = { yaw = 0,  p1 = -10, p2 =  20 },
    craneWork    = { yaw = 0,  p1 = -35, p2 =  40 },
    craneLift    = { yaw = 0,  p1 =  45, p2 = -40 },
    craneSwing   = { yaw = 95, p1 =   0, p2 =   0 },
    cranePlace   = { yaw = 95, p1 = -35, p2 =  40 },
    craneMotorVel   = 70,
    craneMotorForce = 3.0,

    -- Grabber arms (hinge degrees; 0 = closed, 55 = fully open)
    grabOpen     = 55,
    grabClosed   = 5,
    grabMotorVel = 50,

    -- Chainsaw
    sawStowed       = -85,
    sawCutting      =   5,
    sawOscAmp       =  12,       -- degrees of oscillation while cutting
    sawOscHz        =   6.0,
    sawMotorVel     = 140,
    cutMaxTime      =  14.0,     -- hard cap per target
    cutHoleInterval =   0.35,    -- seconds between MakeHole calls
    cutHoleRadius   =   0.55,
    cutHoleDepth    =   1.2,
    cutShapeCap     =   40,      -- stop after ~N holes

    -- Lift-and-move
    liftSettleTime = 1.2,
    liftMaxHeight  = 3.2,
    liftFailsMax   = 3,          -- escalate to critical after this many

    -- Dump Truck request registry
    dumpPrefix      = "level.autobots.dump.",
    dumpIndexKey    = "level.autobots.dumpIndex",
    dumpCounterKey  = "level.autobots.dumpCounter",

    -- Status LEDs (4 separate lights)
    ledIdle  = {0.20, 1.00, 0.30},  -- green
    ledWork  = {1.00, 0.85, 0.20},  -- yellow
    ledError = {1.00, 0.15, 0.15},  -- red
    ledCall  = {0.25, 0.55, 1.00},  -- blue (calling Dump Truck)

    hudBaseY = 20,
}

-- All state names in one table (spec requirement).
local S = {
    IDLE       = "idle",
    GOTO       = "goToTarget",
    POSITION   = "position",
    LIFT       = "liftAndMove",
    SAW        = "chainsaw",
    CALLDUMP   = "callDump",
    RELEASE    = "release",
    ABORTED    = "aborted",
    DISABLED   = "disabled",
}

-- Status -> action mapping.
local ACTION_FOR_STATUS = {
    stuck     = S.LIFT,
    critical  = S.SAW,
    destroyed = S.CALLDUMP,
    damaged   = nil,          -- ignore
}

---------------------------------------------------------------------------
-- INSTANCE STATE
---------------------------------------------------------------------------
local state = {
    veh  = 0,
    body = 0,

    -- Joints
    jCraneYaw = 0,
    jCraneP1  = 0,
    jCraneP2  = 0,
    jGrabL    = 0,
    jGrabR    = 0,
    jSaw      = 0,

    -- Optional cached hook body for faster hookWorldPos()
    craneHook = 0,

    -- Lights
    ledIdle  = 0,
    ledWork  = 0,
    ledError = 0,
    ledCall  = 0,

    -- Identity
    owner    = "",
    hudIndex = 1,

    -- FSM
    st        = S.IDLE,
    wasManual = false,

    -- Target
    report   = nil,              -- current report table
    target   = nil,              -- vehicle handle, may be nil for destroyed
    targetId = nil,
    action   = nil,              -- S.LIFT / S.SAW / S.CALLDUMP

    -- Pathing
    wp            = nil,
    path          = {},
    pathIndex     = 1,
    pathDest      = nil,
    pathDirty     = false,
    lastPathQuery = -99,
    pathFail      = 0,

    -- Driving safety
    lastSteer    = 0,
    lowSpeedT    = 0,
    reverseUntil = 0,
    returnState  = S.IDLE,
    retries      = 0,
    flipT        = 0,

    -- Lift state
    liftPhase     = "approachHook", -- approachHook | closing | lifting | swinging | placing | verifying
    liftT         = 0,
    liftFailCount = 0,
    attachedBody  = nil,
    attachedOffset = {0, 0, 0},
    liftOrigin    = nil,
    liftDrop      = nil,

    -- Saw state
    sawT       = 0,
    sawHoles   = 0,
    sawLastHole = 0,

    -- Dump request guard for the current job
    dumpPosted = false,

    -- Timers
    scanT  = nil,
    pathT  = nil,
    rayT   = nil,
    renewT = nil,

    -- Avoidance cache
    avoid = {},

    -- Last game time
    lastT = 0,
}

local TIMER_KEYS = { "scanT", "pathT", "rayT", "renewT" }

---------------------------------------------------------------------------
-- SMALL PURE HELPERS
---------------------------------------------------------------------------
local function clamp(v, lo, hi)
    if v < lo then return lo elseif v > hi then return hi end
    return v
end

local function nowTime()
    return (GetTime and GetTime()) or 0
end

local function zeroVec()
    if Vec then return Vec(0, 0, 0) end
    return {0, 0, 0}
end

-- Accepts both {x=,y=,z=} and Teardown Vec arrays ([1],[2],[3]).
local function asVec(p)
    if not p then return zeroVec() end
    local x = p.x or p[1] or 0
    local y = p.y or p[2] or 0
    local z = p.z or p[3] or 0
    if Vec then return Vec(x, y, z) end
    return {x, y, z}
end

local function vecX(p) return p.x or p[1] or 0 end
local function vecY(p) return p.y or p[2] or 0 end
local function vecZ(p) return p.z or p[3] or 0 end

-- Self-contained vector serializer.
-- This avoids requiring Autobots.Vec3ToString() in common.lua.
local function vec3ToStringCompat(p)
    local x, y, z
    if type(p) == "table" then
        x = p.x or p[1] or 0
        y = p.y or p[2] or 0
        z = p.z or p[3] or 0
    else
        x = p or 0
        y = 0
        z = 0
    end
    return string.format("%.2f,%.2f,%.2f", x, y, z)
end

local function distXZ(a, b)
    local ax, az = vecX(a), vecZ(a)
    local bx, bz = vecX(b), vecZ(b)
    local dx, dz = ax - bx, az - bz
    return math.sqrt(dx * dx + dz * dz)
end

local function signedAngleXZ(from, to)
    local dot = vecX(from) * vecX(to) + vecZ(from) * vecZ(to)
    local crossY = vecZ(from) * vecX(to) - vecX(from) * vecZ(to)
    return math.deg(atan2(crossY, dot))
end

local function rotateXZ(v, deg)
    local r = math.rad(deg)
    local c, s = math.cos(r), math.sin(r)
    local x = vecX(v)
    local z = vecZ(v)
    if Vec then
        return Vec(x * c + z * s, 0, -x * s + z * c)
    end
    return {x * c + z * s, 0, -x * s + z * c}
end

---------------------------------------------------------------------------
-- RAYCAST HELPER
---------------------------------------------------------------------------
-- Tolerates both common return styles:
--   QueryRaycast(...) -> hit, distance
--   QueryRaycast(...) -> distance
-- Returns distance on hit, or nil on miss/error/no API.
local function raycastDist(origin, dir, maxDist)
    if not QueryRaycast then return nil end

    local ok, a, b = pcall(QueryRaycast, origin, dir, maxDist)
    if not ok then return nil end

    -- Style 1: (boolean hit, number distance)
    if type(a) == "boolean" then
        if a and type(b) == "number" and b > 0 and b <= maxDist then
            return b
        end
        return nil
    end

    -- Style 2: distance only
    if type(a) == "number" then
        if a > 0 and a <= maxDist then
            return a
        end
        return nil
    end

    return nil
end

---------------------------------------------------------------------------
-- TRANSFORM / BODY HELPERS
---------------------------------------------------------------------------
local function safeBodyTransform(b)
    if not b or b == 0 then return nil end
    if IsHandleValid and not IsHandleValid(b) then return nil end
    if not GetBodyTransform then return nil end

    local ok, t = pcall(GetBodyTransform, b)
    if ok and t then return t end
    return nil
end

local function selfT()
    if not state.body or state.body == 0 then
        return { pos = zeroVec(), rot = {0, 0, 0, 1} }
    end

    local t = safeBodyTransform(state.body)
    if t then return t end

    return { pos = zeroVec(), rot = {0, 0, 0, 1} }
end

local function selfPos()
    local t = selfT()
    if t and t.pos then return asVec(t.pos) end
    return zeroVec()
end

local function selfForward()
    local t = selfT()

    local f = zeroVec()
    if TransformToParentVec then
        local ok, res = pcall(TransformToParentVec, t, Vec(0, 0, 1))
        if ok and res then f = asVec(res) end
    end

    f = Vec(vecX(f) * CFG.forwardSign, 0, vecZ(f) * CFG.forwardSign)

    if VecLength and VecLength(f) < 1e-5 then
        return Vec(0, 0, 1)
    end

    if VecNormalize then
        return VecNormalize(f)
    end

    return f
end

local function selfSpeed()
    if not state.body or state.body == 0 then return 0 end
    if not GetBodyVelocity then return 0 end

    local ok, v = pcall(GetBodyVelocity, state.body)
    if ok and v and VecLength then
        return VecLength(v)
    end

    return 0
end

local function selfUpY()
    local t = selfT()
    if not TransformToParentVec then return 1 end

    local ok, u = pcall(TransformToParentVec, t, Vec(0, 1, 0))
    if not ok or not u then return 1 end

    return vecY(u) or 1
end

local function bodyUpY(b)
    local t = safeBodyTransform(b)
    if not t then return 1 end
    if not TransformToParentVec then return 1 end

    local ok, u = pcall(TransformToParentVec, t, Vec(0, 1, 0))
    if not ok or not u then return 1 end

    return vecY(u) or 1
end

local function vehPos(v)
    if not v or v == 0 then return nil end
    if IsHandleValid and not IsHandleValid(v) then return nil end
    if not GetVehicleTransform then return nil end

    local ok, t = pcall(GetVehicleTransform, v)
    if ok and t and t.pos then return asVec(t.pos) end

    return nil
end

local function playerPos()
    if not GetPlayerTransform then return nil end

    local ok, t = pcall(GetPlayerTransform)
    if ok and t and t.pos then return asVec(t.pos) end

    return nil
end

---------------------------------------------------------------------------
-- PHYSICS SETTERS WITH GUARDS
---------------------------------------------------------------------------
local function setBodyTransformSafe(b, transform)
    if not SetBodyTransform then return false end
    if not b or b == 0 then return false end

    local ok = pcall(SetBodyTransform, b, transform)
    return ok and true or false
end

local function setBodyVelocitySafe(b, x, y, z)
    if not SetBodyVelocity then return false end
    if not b or b == 0 then return false end

    local ok = pcall(SetBodyVelocity, b, x, y, z)
    return ok and true or false
end

---------------------------------------------------------------------------
-- BASIC STATE HELPERS
---------------------------------------------------------------------------
local function park(dt)
    if not state.veh or state.veh == 0 then return end
    if not DriveVehicle then return end
    pcall(DriveVehicle, state.veh, 0, 0, 1, dt)
end

local function targetValid()
    if not state.target or state.target == 0 then return false end
    if IsHandleValid then return IsHandleValid(state.target) and true or false end
    return true
end

-- Set the single "active" status LED; others off.
local function setStatus(which)
    local map = {
        idle  = { state.ledIdle,  CFG.ledIdle  },
        work  = { state.ledWork,  CFG.ledWork  },
        error = { state.ledError, CFG.ledError },
        call  = { state.ledCall,  CFG.ledCall  },
    }

    for name, pair in pairs({
        idle  = state.ledIdle,
        work  = state.ledWork,
        error = state.ledError,
        call  = state.ledCall,
    }) do
        if pair and pair ~= 0 then
            if name == which then
                local c = map[name][2]
                if SetLightColor then
                    pcall(SetLightColor, pair, c[1], c[2], c[3])
                end
                if SetLightIntensity then
                    pcall(SetLightIntensity, pair, 2.0)
                end
                if SetLightEnabled then
                    pcall(SetLightEnabled, pair, true)
                end
            else
                if SetLightEnabled then
                    pcall(SetLightEnabled, pair, false)
                end
            end
        end
    end
end

---------------------------------------------------------------------------
-- CRANE / GRABBER / SAW CONTROL
---------------------------------------------------------------------------
-- SetJointMotorTarget signature (per scout.lua precedent):
--   SetJointMotorTarget(joint, targetDeg, maxVel, strength)
-- TODO: API-UNCERTAIN — confirm target unit is degrees for hinge joints.
local function setCrane(pose)
    if state.jCraneYaw and state.jCraneYaw ~= 0 and SetJointMotorTarget then
        pcall(SetJointMotorTarget, state.jCraneYaw, pose.yaw or 0,
              CFG.craneMotorVel, CFG.craneMotorForce)
    end

    if state.jCraneP1 and state.jCraneP1 ~= 0 and SetJointMotorTarget then
        pcall(SetJointMotorTarget, state.jCraneP1, pose.p1 or 0,
              CFG.craneMotorVel, CFG.craneMotorForce)
    end

    if state.jCraneP2 and state.jCraneP2 ~= 0 and SetJointMotorTarget then
        pcall(SetJointMotorTarget, state.jCraneP2, pose.p2 or 0,
              CFG.craneMotorVel, CFG.craneMotorForce)
    end
end

local function setGrabbers(openDeg)
    local v = clamp(openDeg or 0, 0, CFG.grabOpen)

    if state.jGrabL and state.jGrabL ~= 0 and SetJointMotorTarget then
        pcall(SetJointMotorTarget, state.jGrabL, v, CFG.grabMotorVel, 2.0)
    end

    if state.jGrabR and state.jGrabR ~= 0 and SetJointMotorTarget then
        pcall(SetJointMotorTarget, state.jGrabR, -v, CFG.grabMotorVel, 2.0)
    end
end

local function setSaw(angleDeg)
    if state.jSaw and state.jSaw ~= 0 and SetJointMotorTarget then
        pcall(SetJointMotorTarget, state.jSaw, angleDeg or 0,
              CFG.sawMotorVel, 2.5)
    end
end

-- Return the world position of the hook tip (end of second boom segment).
local function hookWorldPos()
    if state.craneHook and state.craneHook ~= 0 then
        local t = safeBodyTransform(state.craneHook)
        if t and t.pos then return asVec(t.pos) end
    end

    -- One-time fallback lookup.
    if FindBody then
        local hb = FindBody("crane_hook")
        if hb and hb ~= 0 then
            state.craneHook = hb
            local t = safeBodyTransform(hb)
            if t and t.pos then return asVec(t.pos) end
        end
    end

    -- Fallback: approximate from chassis + forward.
    local p = selfPos()
    local f = selfForward()
    return Vec(vecX(p) + vecX(f) * 3.0, vecY(p) + 2.2, vecZ(p) + vecZ(f) * 3.0)
end

---------------------------------------------------------------------------
-- PATH MANAGEMENT (throttled QueryPath)
---------------------------------------------------------------------------
local function requestPath(dest)
    state.pathDest  = dest
    state.pathDirty = true
end

local function updatePath(dest, t)
    if not dest then return end

    state.pathDest = dest

    local due
    if state.pathDirty and (t - state.lastPathQuery) >= CFG.pathMinInterval then
        due = true
    else
        due = state.pathT and state.pathT:ready()
    end

    if not due then return end

    state.lastPathQuery = t
    if state.pathT then state.pathT:reset() end
    state.pathDirty = false

    if not QueryPath then
        state.path = {}
        state.pathFail = state.pathFail + 1
        return
    end

    local ok, p = pcall(QueryPath, selfPos(), dest, CFG.pathMaxDist, CFG.pathTargetRadius)

    if ok and p and #p >= 2 then
        state.path = p
        state.pathIndex = 1
        state.pathFail = 0
    else
        state.path = {}
        state.pathFail = state.pathFail + 1
    end
end

---------------------------------------------------------------------------
-- OBSTACLE FAN (wider clearance for a 9 m hull)
---------------------------------------------------------------------------
local function updateAvoidance()
    local p   = selfPos()
    local fwd = selfForward()

    local right = fwd
    if VecCross and VecNormalize then
        right = VecNormalize(VecCross(Vec(0, 1, 0), fwd))
    end

    local function rayFrom(origin, dir, maxDist)
        return raycastDist(origin, dir, maxDist)
    end

    local nose = VecAdd(p, VecScale(fwd, 2.2))
    nose[2] = vecY(p) + 0.6

    state.avoid.f  = rayFrom(nose, fwd, CFG.avoidDist)
    state.avoid.fl = rayFrom(nose, rotateXZ(fwd,  25), CFG.avoidDist)
    state.avoid.fr = rayFrom(nose, rotateXZ(fwd, -25), CFG.avoidDist)

    local oR = VecAdd(p, VecScale(right,  1.2))
    local oL = VecAdd(p, VecScale(right, -1.2))
    oR[2] = vecY(p) + 0.6
    oL[2] = vecY(p) + 0.6

    state.avoid.r = rayFrom(oR, right, CFG.sideDist)
    state.avoid.l = rayFrom(oL, VecScale(right, -1), CFG.sideDist)
end

---------------------------------------------------------------------------
-- DRIVING CORE (mirrors scout.lua pattern, but followPath returns distance)
---------------------------------------------------------------------------
local function enterReverse(t)
    state.returnState  = state.st
    state.st           = "reverse"
    state.reverseUntil = t + CFG.reverseTime
    state.retries      = state.retries + 1
    state.lowSpeedT    = 0
end

-- Drive toward a world point. Returns horizontal distance remaining.
local function driveTowards(point, driveBase, maxSpeed, dt, t)
    local pos = selfPos()
    local fwd = selfForward()
    local pv  = asVec(point)

    local to = VecSub(pv, pos)
    to[2] = 0

    local d = VecLength(to)
    local dir = d > 0.01 and VecScale(to, 1 / d) or fwd
    local ang = signedAngleXZ(fwd, dir)
    local a   = math.abs(ang)

    local steer = clamp(ang / CFG.steerFullDeg, -1, 1) * CFG.steerSign
    local drive = driveBase * math.max(0.25, 1 - a / 120)

    if a > 100 then
        drive, steer = -0.30, -steer
    end

    if d < 4.0 then
        drive = drive * (d / 4.0)
    end

    if d < 1.2 then
        park(dt)
        state.lastSteer = steer
        return d
    end

    if selfSpeed() > maxSpeed then
        drive = 0
    end

    local av = state.avoid

    if av.f and av.f < CFG.stopDist then
        enterReverse(t)
        return d
    elseif av.f and av.f < CFG.slowDist then
        drive = drive * 0.3
    end

    if av.l and av.l < 1.6 then
        steer = steer - 0.5 * CFG.steerSign
    end

    if av.r and av.r < 1.6 then
        steer = steer + 0.5 * CFG.steerSign
    end

    steer = clamp(steer, -1, 1)
    state.lastSteer = steer

    if DriveVehicle then
        pcall(DriveVehicle, state.veh, drive, steer, 0, dt)
    end

    if drive > 0.25 and selfSpeed() < CFG.stuckSpeed then
        state.lowSpeedT = state.lowSpeedT + dt
    else
        state.lowSpeedT = 0
    end

    if state.lowSpeedT > CFG.stuckTime then
        enterReverse(t)
    end

    return d
end

-- Follow the cached path.
-- Returns:
--   number = remaining horizontal distance to current target
--   nil    = no path and no destination
local function followPath(dt, driveBase, maxSpeed, t)
    if #state.path == 0 then
        if state.pathDest then
            return driveTowards(state.pathDest, driveBase, maxSpeed, dt, t)
        end
        return nil
    end

    local p = selfPos()

    while state.pathIndex <= #state.path
          and distXZ(p, state.path[state.pathIndex]) < CFG.pointReachDist do
        state.pathIndex = state.pathIndex + 1
    end

    if state.pathIndex > #state.path then
        return 0
    end

    return driveTowards(state.path[state.pathIndex], driveBase, maxSpeed, dt, t)
end

---------------------------------------------------------------------------
-- REPORT SELECTION (severity first, then distance)
---------------------------------------------------------------------------
-- Severity ordering (higher index = higher priority).
local SEVERITY_RANK = {
    damaged   = 0,   -- ignored anyway
    stuck     = 1,
    critical  = 2,
    destroyed = 3,
}

local function pickBestReport(t)
    local p = selfPos()
    local best, bestScore = nil, -1

    for _, r in ipairs(Report.GetOpenReports()) do
        local action = ACTION_FOR_STATUS[r.status]
        if action then
            local d = distXZ(p, r.position)
            if d <= CFG.scanRadius then
                local held = Claim.Owner(r.targetVehicleId, t)
                if not held or held == state.owner then
                    -- Score: severity dominates, distance breaks ties.
                    local score = SEVERITY_RANK[r.status] * 1000
                                + (r.scoutVerified and 50 or 0)
                                - d / CFG.scanRadius * 10

                    if score > bestScore then
                        bestScore = score
                        best = r
                    end
                end
            end
        end
    end

    return best
end

---------------------------------------------------------------------------
-- DUMP TRUCK REQUEST (registry-backed)
---------------------------------------------------------------------------
local _dumpCounter = 0

local function makeDumpId()
    local t = nowTime()

    if GetInt and SetInt then
        _dumpCounter = (GetInt(CFG.dumpCounterKey) or 0) + 1
        SetInt(CFG.dumpCounterKey, _dumpCounter)
    else
        _dumpCounter = _dumpCounter + 1
    end

    return string.format("d_%d_%d", math.floor(t * 1000), _dumpCounter)
end

-- Public writer used by Repair Man and usable by tests / other bots.
-- Registry format remains exactly:
--   level.autobots.dump.<id>.position
--   level.autobots.dump.<id>.time
--   level.autobots.dump.<id>.handled
--   level.autobots.dump.<id>.reason
--   level.autobots.dump.<id>.sourceReportId
function Autobots.PostDumpRequest(position, reason, sourceReportId, now)
    now = now or nowTime()

    local id  = makeDumpId()
    local key = CFG.dumpPrefix .. id

    SetString(key .. ".position",        vec3ToStringCompat(position))
    SetFloat (key .. ".time",            now)
    SetBool  (key .. ".handled",         false)
    SetString(key .. ".reason",          reason or "demolished")
    SetString(key .. ".sourceReportId",  sourceReportId or "")

    local idx = GetString(CFG.dumpIndexKey) or ""
    if idx == "" then
        idx = id
    else
        idx = idx .. "," .. id
    end
    SetString(CFG.dumpIndexKey, idx)

    return id
end

local function postDumpIfNeeded(reason, position, sourceReportId, t)
    if state.dumpPosted then return nil end
    if not position then return nil end

    local id = Autobots.PostDumpRequest(
        position,
        reason or "demolished",
        sourceReportId or (state.report and state.report.id) or "",
        t or nowTime()
    )

    state.dumpPosted = true
    return id
end

---------------------------------------------------------------------------
-- ESCALATION HELPER
---------------------------------------------------------------------------
-- Posts a new critical report after repeated lift failures and explicitly
-- writes the reasons field so tests and other bots can reliably read it.
local function escalateToCritical(newPos, t)
    local targetId = state.targetId
    if not targetId then return nil end

    local health = 0
    if targetValid() then
        health = Autobots.GetVehicleHealth(state.target) or 0
    end

    local pos = newPos or (state.report and state.report.position) or {x = 0, y = 0, z = 0}
    local oldReportId = state.report and state.report.id

    local newId = Report.PostReport(
        targetId,
        health,
        pos,
        "repairman",
        t or nowTime(),
        "critical",
        { force = true, reasons = { "lift-failed" } }
    )

    -- Fallback: if PostReport did not return the id in some mock/build,
    -- use the last id in the legacy report index.
    if not newId or newId == "" then
        local idx = (GetString and GetString(REPORT_INDEX_KEY)) or ""
        newId = idx:match("([^,]+)$")
    end

    -- Explicitly guarantee the reasons field.
    if newId and newId ~= "" and SetString then
        SetString(REPORT_PREFIX .. newId .. ".reasons", "lift-failed")
    end

    -- Mark the original stuck report handled so it is not reprocessed.
    if oldReportId then
        Report.MarkHandled(oldReportId)
    end

    return newId
end

---------------------------------------------------------------------------
-- TARGET LIFECYCLE
---------------------------------------------------------------------------
local function abortTarget(reason, t)
    if state.targetId then
        Claim.Release(state.targetId, state.owner)
    end

    -- Clear any active attachment.
    state.attachedBody = nil
    state.attachedOffset = {0, 0, 0}

    setCrane(CFG.craneRest)
    setGrabbers(CFG.grabOpen)
    setSaw(CFG.sawStowed)

    Autobots.Debug.print("repairman abort: " .. tostring(reason))

    state.report     = nil
    state.target     = nil
    state.targetId   = nil
    state.action     = nil
    state.dumpPosted = false

    state.path = {}
    state.pathDest = nil
    state.wp = nil

    state.st = S.IDLE
    setStatus("idle")
end

local function beginWork(r, t)
    state.report   = r
    state.targetId = r.targetVehicleId

    state.action = ACTION_FOR_STATUS[r.status]
    if not state.action then
        abortTarget("no-action-for-status", t)
        return
    end

    -- Reset per-job state.
    state.dumpPosted     = false
    state.liftPhase      = "approachHook"
    state.liftT          = 0
    state.attachedBody   = nil
    state.attachedOffset = {0, 0, 0}
    state.liftOrigin     = nil
    state.liftDrop       = nil
    state.liftFailCount  = 0
    state.sawT           = 0
    state.sawHoles       = 0
    state.sawLastHole    = 0

    -- Resolve handle from id. Registry stores stringified handle.
    -- FindVehicles returns handles; match by string id.
    state.target = nil
    if FindVehicles then
        local ok, list = pcall(FindVehicles, "", true)
        if ok and list then
            for _, v in ipairs(list) do
                if tostring(v) == r.targetVehicleId then
                    state.target = v
                    break
                end
            end
        end
    end

    -- For destroyed vehicles, no physical target is required.
    if state.action ~= S.CALLDUMP and not state.target then
        abortTarget("target-handle-lost", t)
        return
    end

    -- Skip if the player is inside the target.
    if state.target and GetPlayerVehicle() == state.target then
        abortTarget("player-entered", t)
        return
    end

    if not Claim.Try(state.targetId, state.owner, t, CFG.claimTTL) then
        abortTarget("claim-failed", t)
        return
    end

    -- Destroyed: do nothing physical, immediately call Dump Truck.
    if state.action == S.CALLDUMP then
        state.st = S.CALLDUMP
        state.liftT = 0
        state.path = {}
        state.pathDest = nil
        state.wp = nil

        setCrane(CFG.craneRest)
        setGrabbers(CFG.grabOpen)
        setSaw(CFG.sawStowed)

        setStatus("call")

        Autobots.Toast.show(
            string.format("REPAIR MAN: Calling Dump Truck for #%s", state.targetId),
            4.0,
            CFG.ledCall
        )

        return
    end

    -- Drive to standoff for LIFT / SAW.
    local tp = vehPos(state.target)
    if not tp then
        abortTarget("target-position-lost", t)
        return
    end

    tp = asVec(tp)

    local dir = VecSub(selfPos(), tp)
    dir[2] = 0

    local l = VecLength(dir)
    dir = l > 0.01 and VecScale(dir, 1 / l) or Vec(1, 0, 0)

    state.wp = VecAdd(tp, VecScale(dir, CFG.standoff))
    requestPath(state.wp)

    state.st = S.GOTO
    state.retries = 0
    state.pathFail = 0

    if state.renewT then state.renewT:reset() end

    setCrane(CFG.craneReady)
    setGrabbers(CFG.grabOpen)
    setSaw(CFG.sawStowed)

    local label = ({
        [S.LIFT] = "Recovering",
        [S.SAW]  = "Demolishing",
    })[state.action] or "Handling"

    Autobots.Toast.show(
        string.format("REPAIR MAN: %s vehicle #%s", label, state.targetId),
        4.0,
        CFG.ledWork
    )

    setStatus("work")
end

---------------------------------------------------------------------------
-- LIFT-AND-MOVE (stuck)
---------------------------------------------------------------------------
-- Find a nearby flat, clear spot to set the car down. Uses radial raycasts.
local function findDropSpot(center)
    center = asVec(center)

    local best, bestScore = nil, -1

    for ring = 1, 4 do
        local r = 6 + ring * 3

        for i = 0, 11 do
            local a = (i / 12) * 2 * math.pi
            local c = Vec(
                vecX(center) + math.cos(a) * r,
                vecY(center),
                vecZ(center) + math.sin(a) * r
            )

            -- Ground check: ray down, expect hit within expected band.
            local gDist = raycastDist(
                Vec(vecX(c), vecY(c) + 3, vecZ(c)),
                Vec(0, -1, 0),
                6.0
            )

            if gDist and gDist > 2.5 and gDist < 3.6 then
                -- Clearance check: ray out at 1 m height, expect no hit.
                local cDist = raycastDist(
                    Vec(vecX(c), vecY(c) + 1, vecZ(c)),
                    Vec(math.cos(a), 0, math.sin(a)),
                    3.0
                )

                local score = 10 - ring
                if not cDist then score = score + 5 end

                if score > bestScore then
                    bestScore = score
                    local gy = vecY(c) + 3 - gDist
                    best = Vec(vecX(c), gy + 0.4, vecZ(c))
                end
            end
        end

        if best then break end
    end

    return best or Vec(vecX(center), vecY(center) + 0.4, vecZ(center))
end

local function liftTick(dt, t)
    if not targetValid() then
        abortTarget("target-lost", t)
        return
    end

    if GetPlayerVehicle() == state.target then
        abortTarget("player-entered", t)
        return
    end

    if not Claim.Renew(state.targetId, state.owner, t, CFG.claimTTL) then
        abortTarget("claim-lost", t)
        return
    end

    park(dt)
    state.liftT = state.liftT + dt

    local tp = vehPos(state.target)
    if not tp then
        abortTarget("target-position-lost", t)
        return
    end

    tp = asVec(tp)

    local hook = hookWorldPos()

    if state.liftPhase == "approachHook" then
        setCrane(CFG.craneWork)
        setGrabbers(CFG.grabOpen)

        -- Wait until hook is close to target top.
        local targetTop = Vec(vecX(tp), vecY(tp) + 1.2, vecZ(tp))

        if VecLength(VecSub(hook, targetTop)) < 1.0 or state.liftT > 4.0 then
            state.liftPhase = "closing"
            state.liftT = 0
        end

    elseif state.liftPhase == "closing" then
        setGrabbers(CFG.grabClosed)

        if state.liftT > 1.0 then
            -- "Attach": remember the body + offset.
            --
            -- TODO: API-UNCERTAIN — ConstrainPosition / ConstrainOrientation.
            -- We use a kinematic-follow approach: store body + offset and
            -- move the body each frame via SetBodyTransform. This avoids
            -- relying on uncertain constraint APIs.
            local tb = nil
            if GetVehicleBody then
                local ok, res = pcall(GetVehicleBody, state.target)
                if ok then tb = res end
            end

            if not tb or tb == 0 then
                state.liftPhase = "verifying"
                state.liftT = 0
                return
            end

            local bt = safeBodyTransform(tb)
            if not bt or not bt.pos then
                state.liftPhase = "verifying"
                state.liftT = 0
                return
            end

            state.attachedBody = tb
            state.attachedOffset = VecSub(asVec(bt.pos), hook)
            state.liftOrigin = asVec(bt.pos)
            state.liftDrop   = findDropSpot(tp)

            state.liftPhase = "lifting"
            state.liftT     = 0
        end

    elseif state.liftPhase == "lifting" then
        setCrane(CFG.craneLift)

        -- Move the attached body to follow the hook + offset.
        if state.attachedBody and state.attachedBody ~= 0 then
            local desired = VecAdd(hook, asVec(state.attachedOffset))
            desired[2] = math.max(vecY(desired), vecY(tp) + 0.5)

            local bt = safeBodyTransform(state.attachedBody)
            if bt then
                setBodyTransformSafe(state.attachedBody, { pos = desired, rot = bt.rot })
            end

            setBodyVelocitySafe(state.attachedBody, 0, 0, 0)
        end

        if state.liftT > CFG.liftSettleTime + 1.5 then
            state.liftPhase = "swinging"
            state.liftT = 0
        end

    elseif state.liftPhase == "swinging" then
        setCrane(CFG.craneSwing)

        if state.attachedBody and state.attachedBody ~= 0 then
            local desired = VecAdd(hook, asVec(state.attachedOffset))

            local bt = safeBodyTransform(state.attachedBody)
            if bt then
                setBodyTransformSafe(state.attachedBody, { pos = desired, rot = bt.rot })
            end
        end

        if state.liftT > 2.0 then
            state.liftPhase = "placing"
            state.liftT = 0
        end

    elseif state.liftPhase == "placing" then
        setCrane(CFG.cranePlace)

        if state.attachedBody and state.attachedBody ~= 0 and state.liftDrop then
            -- Ease the body down toward the drop spot.
            local bt = safeBodyTransform(state.attachedBody)
            if bt and bt.pos then
                local bp = asVec(bt.pos)
                local k  = clamp(state.liftT / 2.0, 0, 1)

                local p = Vec(
                    vecX(bp) + (vecX(state.liftDrop) - vecX(bp)) * 0.05,
                    vecY(state.liftDrop) + (1 - k) * (vecY(bp) - vecY(state.liftDrop)),
                    vecZ(bp) + (vecZ(state.liftDrop) - vecZ(bp)) * 0.05
                )

                setBodyTransformSafe(state.attachedBody, { pos = p, rot = bt.rot })
            end
        end

        if state.liftT > 2.5 then
            state.liftPhase = "verifying"
            state.liftT = 0

            -- Release the attachment.
            state.attachedBody = nil
            setGrabbers(CFG.grabOpen)
        end

    elseif state.liftPhase == "verifying" then
        setCrane(CFG.craneRest)

        if state.liftT > 1.5 then
            -- Verify: target moved AND is upright.
            local newTp = vehPos(state.target)
            if not newTp then
                newTp = state.report and state.report.position or tp
            end

            newTp = asVec(newTp)

            local moved = state.liftOrigin and distXZ(newTp, state.liftOrigin) > 1.5

            local tb = nil
            if GetVehicleBody then
                local ok, res = pcall(GetVehicleBody, state.target)
                if ok then tb = res end
            end

            local upY = tb and bodyUpY(tb) or 1
            local upright = upY > 0.7

            if moved and upright then
                if state.report and state.report.id then
                    Report.MarkHandled(state.report.id)
                end

                Autobots.Toast.show(
                    string.format("REPAIR MAN: Vehicle #%s relocated.", state.targetId),
                    4.0,
                    CFG.ledIdle
                )

                abortTarget("lift-ok", t)
            else
                state.liftFailCount = state.liftFailCount + 1

                -- Persist fail count in registry for escalation.
                local fk = "level.autobots.liftFails." .. tostring(state.targetId)
                if SetInt then
                    SetInt(fk, state.liftFailCount)
                end

                if state.liftFailCount >= CFG.liftFailsMax then
                    -- Escalate: rewrite the report as critical.
                    escalateToCritical(newTp, t)

                    Autobots.Toast.show(
                        string.format(
                            "REPAIR MAN: Lift failed %dx — escalated #%s.",
                            state.liftFailCount,
                            tostring(state.targetId)
                        ),
                        5.0,
                        CFG.ledError
                    )
                end

                abortTarget("lift-failed", t)
            end
        end
    end
end

---------------------------------------------------------------------------
-- CHAINSAW (critical)
---------------------------------------------------------------------------
local function sparksAt(pos)
    -- Guard particle APIs. If unavailable, silently skip visuals.
    if not (ParticleReset and ParticleType and ParticleColor and
            ParticleRadius and ParticleEmissive and ParticleGravity and
            ParticleDrag and ParticleCollide and SpawnParticle) then
        return
    end

    pcall(ParticleReset)
    pcall(ParticleType, "spark")
    pcall(ParticleColor, 1.0, 0.75, 0.2, 0.1, 0.4, 1.0)
    pcall(ParticleRadius, 0.03, 0.01, "linear")
    pcall(ParticleEmissive, 6, 0, "easeout")
    pcall(ParticleGravity, 0, -9)
    pcall(ParticleDrag, 0.3, 0.1)
    pcall(ParticleCollide, 0.4, 0.2)

    for i = 1, 6 do
        local v = Vec(
            (math.random() - 0.5) * 4,
            math.random() * 3 + 1,
            (math.random() - 0.5) * 4
        )
        pcall(SpawnParticle, pos, v, 0.6)
    end
end

local function sawTick(dt, t)
    -- If the target disappeared after cutting began, still call the Dump Truck.
    if not targetValid() then
        if state.report and (state.sawHoles > 0 or state.sawT > 1.0) then
            postDumpIfNeeded("demolished", state.report.position, state.report.id, t)

            if state.report.id then
                Report.MarkHandled(state.report.id)
            end

            setStatus("call")

            Autobots.Toast.show(
                string.format(
                    "REPAIR MAN: Dump Truck called for #%s.",
                    tostring(state.targetId)
                ),
                4.0,
                CFG.ledCall
            )

            state.st = S.CALLDUMP
            state.liftT = 0
            return
        else
            if state.report and state.report.id then
                Report.MarkHandled(state.report.id)
            end

            abortTarget("target-lost", t)
            return
        end
    end

    if GetPlayerVehicle() == state.target then
        abortTarget("player-entered", t)
        return
    end

    if not Claim.Renew(state.targetId, state.owner, t, CFG.claimTTL) then
        abortTarget("claim-lost", t)
        return
    end

    park(dt)
    state.sawT = state.sawT + dt

    -- Swing saw down onto the car.
    setCrane(CFG.craneReady)
    setGrabbers(CFG.grabOpen)

    local osc = math.sin(t * CFG.sawOscHz * 2 * math.pi) * CFG.sawOscAmp
    setSaw(CFG.sawCutting + osc)

    local rawTp = vehPos(state.target)
    if not rawTp then
        rawTp = state.report and state.report.position
    end

    local tp = asVec(rawTp)
    local cutPos = Vec(vecX(tp), vecY(tp) + 0.9, vecZ(tp))

    -- Rate-limited MakeHole.
    -- TODO: API-UNCERTAIN — MakeHole signature. Assumed:
    --   MakeHole(Vec3 position, float radius, [float depth], [bool silent])
    if MakeHole and (t - state.sawLastHole) >= CFG.cutHoleInterval
       and state.sawHoles < CFG.cutShapeCap then

        -- Stagger holes along a line across the car.
        local offset = (state.sawHoles - CFG.cutShapeCap / 2) * 0.35
        local f = selfForward()

        local r = f
        if VecCross and VecNormalize then
            r = VecNormalize(VecCross(Vec(0, 1, 0), f))
        end

        local p = VecAdd(cutPos, VecScale(r, offset))

        pcall(MakeHole, p, CFG.cutHoleRadius, CFG.cutHoleDepth, true)
        sparksAt(p)

        state.sawLastHole = t
        state.sawHoles = state.sawHoles + 1

        -- Flashing point light.
        if PointLight then
            pcall(PointLight, p, 1.0, 0.6, 0.1, 3.0 * (0.5 + 0.5 * math.sin(t * 30)))
        end

        -- Camera shake if player is near.
        -- TODO: API-UNCERTAIN — camera shake API name.
        local pp = playerPos()
        if pp and ShakeCamera then
            local d = VecLength(VecSub(pp, p))
            if d < 12 then
                pcall(ShakeCamera, 0.15 * (1 - d / 12))
            end
        end
    end

    -- Termination: timer cap OR target effectively gone.
    local h = Autobots.GetVehicleHealth(state.target)
    local done = state.sawT > CFG.cutMaxTime
              or state.sawHoles >= CFG.cutShapeCap
              or h <= 0.05

    if done then
        -- Post Dump Truck request, then mark original report handled.
        postDumpIfNeeded("demolished", tp, state.report and state.report.id, t)

        if state.report and state.report.id then
            Report.MarkHandled(state.report.id)
        end

        Autobots.Toast.show(
            string.format(
                "REPAIR MAN: Dump Truck called for #%s.",
                tostring(state.targetId)
            ),
            4.0,
            CFG.ledCall
        )

        setStatus("call")
        state.st = S.CALLDUMP
        state.liftT = 0   -- reuse as a "cool-down until leave" timer
    end
end

---------------------------------------------------------------------------
-- CALL-DUMP (destroyed OR post-saw cooldown)
---------------------------------------------------------------------------
local function callDumpTick(dt, t)
    park(dt)
    state.liftT = state.liftT + dt

    if not state.dumpPosted and state.report then
        local pos = nil

        if targetValid() then
            pos = vehPos(state.target)
        end

        if not pos and state.report.position then
            pos = state.report.position
        end

        if pos then
            local reason =
                (state.report.status == "destroyed") and "destroyed" or "demolished"

            postDumpIfNeeded(reason, pos, state.report.id, t)

            if state.report.id then
                Report.MarkHandled(state.report.id)
            end

            setStatus("call")

            Autobots.Toast.show(
                string.format(
                    "REPAIR MAN: Dump Truck called for #%s.",
                    tostring(state.targetId or state.report.targetVehicleId or "?")
                ),
                4.0,
                CFG.ledCall
            )
        else
            -- No usable position. Do not leave the report open forever.
            if state.report.id then
                Report.MarkHandled(state.report.id)
            end

            abortTarget("no-position", t)
            return
        end
    end

    if state.liftT > 3.0 then
        abortTarget("dump-called", t)
    end
end

---------------------------------------------------------------------------
-- STATE DISPATCH (goToTarget / position)
---------------------------------------------------------------------------
local function goToTick(dt, t)
    if not targetValid() then
        abortTarget("target-lost", t)
        return
    end

    if GetPlayerVehicle() == state.target then
        abortTarget("player-entered", t)
        return
    end

    if not Claim.Renew(state.targetId, state.owner, t, CFG.claimTTL) then
        abortTarget("claim-lost", t)
        return
    end

    updatePath(state.wp, t)

    local d = followPath(dt, CFG.approachDrive, CFG.maxSpeedApproach, t)

    if d and d < CFG.arriveDist and selfSpeed() < CFG.arriveMaxSpeed then
        state.st = S.POSITION
        state.liftT = 0
    end
end

local function positionTick(dt, t)
    park(dt)
    state.liftT = state.liftT + dt

    -- Small settle delay before starting work.
    if state.liftT > 0.8 then
        if state.action == S.LIFT then
            state.st = S.LIFT
            state.liftPhase = "approachHook"
            state.liftT = 0
        elseif state.action == S.SAW then
            state.st = S.SAW
            state.sawT = 0
        elseif state.action == S.CALLDUMP then
            state.st = S.CALLDUMP
            state.liftT = 0
        end
    end
end

local function reverseTick(dt, t)
    if DriveVehicle then
        pcall(DriveVehicle, state.veh, CFG.reverseDrive, -state.lastSteer, 0, dt)
    end

    if t >= state.reverseUntil then
        if state.retries > CFG.maxRetries then
            abortTarget("unreachable", t)
        else
            state.pathDirty = true
            state.st = state.returnState
        end
    end
end

---------------------------------------------------------------------------
-- REPORT POLLING
---------------------------------------------------------------------------
local function scanTick(t)
    if state.st ~= S.IDLE then return end

    local r = pickBestReport(t)
    if r then
        beginWork(r, t)
    end
end

---------------------------------------------------------------------------
-- INIT
---------------------------------------------------------------------------
function init()
    state.body = (FindBody and FindBody("chassis")) or 0

    if state.body and state.body ~= 0 then
        if GetBodyVehicle then
            local ok, v = pcall(GetBodyVehicle, state.body)
            if ok then state.veh = v or 0 end
        end
    end

    if not state.veh or state.veh == 0 then
        if FindVehicle then
            state.veh = FindVehicle("repairman") or 0
        end

        if state.veh and state.veh ~= 0 and GetVehicleBody then
            local ok, b = pcall(GetVehicleBody, state.veh)
            if ok then state.body = b or 0 end
        end
    end

    if not state.veh or state.veh == 0 then
        Autobots.Toast.show(
            "REPAIR MAN: init failed (no vehicle handle)",
            5,
            CFG.ledError
        )
        return
    end

    state.jCraneYaw = (FindJoint and FindJoint("crane_yaw")) or 0
    state.jCraneP1  = (FindJoint and FindJoint("crane_p1")) or 0
    state.jCraneP2  = (FindJoint and FindJoint("crane_p2")) or 0
    state.jGrabL    = (FindJoint and FindJoint("grab_l")) or 0
    state.jGrabR    = (FindJoint and FindJoint("grab_r")) or 0
    state.jSaw      = (FindJoint and FindJoint("saw_arm")) or 0

    state.craneHook = (FindBody and FindBody("crane_hook")) or 0

    state.ledIdle  = (FindLight and FindLight("led_idle")) or 0
    state.ledWork  = (FindLight and FindLight("led_work")) or 0
    state.ledError = (FindLight and FindLight("led_error")) or 0
    state.ledCall  = (FindLight and FindLight("led_call")) or 0

    local n = ((GetInt and GetInt("level.autobots.repairmanCount")) or 0) + 1
    if SetInt then
        SetInt("level.autobots.repairmanCount", n)
    end

    state.hudIndex = n

    local t0 = nowTime()
    math.randomseed(math.floor(t0 * 1000) + n * 6151)

    state.owner = string.format(
        "rm%d_%d_%d",
        n,
        math.floor(t0 * 1000),
        math.random(1000, 9999)
    )

    state.scanT  = Autobots.MakeTimer(CFG.scanInterval)
    state.pathT  = Autobots.MakeTimer(CFG.pathInterval)
    state.rayT   = Autobots.MakeTimer(CFG.rayInterval)
    state.renewT = Autobots.MakeTimer(CFG.claimRenew)

    -- Stagger multiple Repair Men.
    state.scanT.last = -math.random() * CFG.scanInterval

    state.dumpPosted = false

    setCrane(CFG.craneRest)
    setGrabbers(CFG.grabOpen)
    setSaw(CFG.sawStowed)
    setStatus("idle")

    Autobots.Toast.show(
        "REPAIR MAN online (Armored Goose).",
        4.0,
        CFG.ledIdle
    )
end

---------------------------------------------------------------------------
-- TICK
---------------------------------------------------------------------------
function tick(dt)
    if not state.veh or state.veh == 0 then return end
    if IsHandleValid and not IsHandleValid(state.veh) then return end

    local t = nowTime()
    state.lastT = t

    for _, k in ipairs(TIMER_KEYS) do
        if state[k] then state[k]:update(t) end
    end

    -- Debug toggle. TODO: verify raw-key input identifiers ("f8").
    if InputPressed and InputPressed("f8") then
        Autobots.Debug.toggle()
    end

    if HasKey and HasKey("level.autobots.debug") then
        Autobots.Debug.enabled = GetBool("level.autobots.debug")
    end

    -- Manual yield.
    local manual = (GetPlayerVehicle and GetPlayerVehicle() == state.veh)

    if manual then
        if not state.wasManual then
            if state.targetId then
                Claim.Release(state.targetId, state.owner)
            end

            state.attachedBody = nil
            state.attachedOffset = {0, 0, 0}

            state.target     = nil
            state.targetId   = nil
            state.report     = nil
            state.action     = nil
            state.dumpPosted = false

            state.path = {}
            state.pathDest = nil
            state.wp = nil

            state.st = S.IDLE

            setCrane(CFG.craneRest)
            setGrabbers(CFG.grabOpen)
            setSaw(CFG.sawStowed)

            Autobots.Toast.show(
                "REPAIR MAN: manual control. Exit to resume AI.",
                3.0,
                CFG.ledWork
            )
        end

        state.wasManual = true
        return

    elseif state.wasManual then
        state.wasManual = false
        setStatus("idle")

        Autobots.Toast.show(
            "REPAIR MAN: AI control resumed.",
            2.5,
            CFG.ledIdle
        )
    end

    -- Safety: flipped / destroyed.
    if selfUpY() < CFG.flipUpDot then
        state.flipT = state.flipT + dt
    else
        state.flipT = 0
    end

    local health = Autobots.GetVehicleHealth(state.veh)

    if state.st ~= S.DISABLED and
       (state.flipT > CFG.flipTime or health <= 0.05) then

        if state.targetId then
            Claim.Release(state.targetId, state.owner)
        end

        state.attachedBody = nil
        state.attachedOffset = {0, 0, 0}
        state.dumpPosted = false

        state.st = S.DISABLED
        setStatus("error")

        Autobots.Toast.show(
            "REPAIR MAN: fault (flipped/destroyed) - AI halted.",
            4.0,
            CFG.ledError
        )
    end

    if state.st == S.DISABLED then
        park(dt)
        return
    end

    if state.rayT and state.rayT:ready() then
        updateAvoidance()
    end

    if state.st == S.IDLE then
        if state.scanT and state.scanT:ready() then
            scanTick(t)
        end

        if not state.job then
            -- No active job; keep equipment stowed.
        end

        park(dt)

    elseif state.st == S.GOTO then
        goToTick(dt, t)

    elseif state.st == S.POSITION then
        positionTick(dt, t)

    elseif state.st == S.LIFT then
        liftTick(dt, t)

    elseif state.st == S.SAW then
        sawTick(dt, t)

    elseif state.st == S.CALLDUMP then
        callDumpTick(dt, t)

    elseif state.st == "reverse" then
        reverseTick(dt, t)

    else
        state.st = S.IDLE
        setStatus("idle")
        park(dt)
    end

    -- Debug overlay.
    if Autobots.Debug.enabled and state.body then
        Autobots.Debug.print(string.format(
            "rm%d st=%s act=%s tgt=%s phase=%s fails=%d holes=%d dumpPosted=%s",
            state.hudIndex,
            state.st,
            tostring(state.action),
            tostring(state.targetId),
            tostring(state.liftPhase),
            state.liftFailCount,
            state.sawHoles,
            tostring(state.dumpPosted)
        ))

        if state.wp then
            local w = asVec(state.wp)
            Autobots.Debug.cross(
                {x = vecX(w), y = vecY(w), z = vecZ(w)},
                0.6,
                {1, 1, 0}
            )
        end

        for i = state.pathIndex, #state.path - 1 do
            local a = asVec(state.path[i])
            local b = asVec(state.path[i + 1])

            Autobots.Debug.line(
                {x = vecX(a), y = vecY(a), z = vecZ(a)},
                {x = vecX(b), y = vecY(b), z = vecZ(b)},
                {0, 1, 1}
            )
        end

        if targetValid() then
            local tp = vehPos(state.target)
            if tp then
                tp = asVec(tp)
                Autobots.Debug.cross(
                    {x = vecX(tp), y = vecY(tp) + 1, z = vecZ(tp)},
                    0.7,
                    {1, 0.2, 0.2}
                )
            end
        end
    end
end

---------------------------------------------------------------------------
-- DRAW
---------------------------------------------------------------------------
function draw(dt)
    Autobots.Toast.draw(dt)

    if not state.veh or state.veh == 0 then return end

    UiPush()
        UiTranslate(20, CFG.hudBaseY + (state.hudIndex - 1) * 80)
        UiAlign("left top")
        UiFont("bold.ttf", 16)
        UiColor(1, 1, 1, 0.9)

        UiText(string.format(
            "REPAIR MAN %d: %s%s",
            state.hudIndex,
            state.st,
            state.wasManual and " (manual)" or ""
        ))

        UiFont("regular.ttf", 13)

        if state.targetId then
            UiTranslate(0, 18)
            UiColor(1, 0.85, 0.2, 0.9)
            UiText(string.format(
                "TARGET #%s | action=%s | phase=%s",
                tostring(state.targetId),
                tostring(state.action),
                tostring(state.liftPhase)
            ))
        end

        if state.dumpPosted then
            UiTranslate(0, 18)
            UiColor(0.25, 0.55, 1.0, 0.9)
            UiText("DUMP REQUEST POSTED")
        end

        if state.st == S.SAW then
            UiTranslate(0, 18)

            local pr = clamp(state.sawT / CFG.cutMaxTime, 0, 1)

            UiColor(0.15, 0.15, 0.15, 0.7)
            UiRect(180, 8)

            UiColor(1, 0.4, 0.1, 0.95)
            UiRect(180 * pr, 8)
        end
    UiPop()
end