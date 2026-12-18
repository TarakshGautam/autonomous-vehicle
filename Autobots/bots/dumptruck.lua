#include "../lib/common.lua"
--[[
    AutoBots - Dump Truck behavior (bots/dumptruck.lua)

    Role:
      Reads dump requests posted by Repair Man:
        level.autobots.dump.<id>

      Drives to the wreck, loads debris/wreck bodies into the dump bed using
      the onboard crane for large pieces and gentle pushes for small debris,
      chooses a semi-random dump location, drives there, tilts the bed,
      dumps the cargo, marks the request handled, and optionally returns for
      remaining wreckage.

    Architecture:
      - Teardown runs each <script> in its own Lua state.
      - Cross-bot communication is registry-only.
      - This file includes ../lib/common.lua and uses Autobots.Dump helpers.

    Safety:
      - AI fully yields when GetPlayerVehicle() == this truck.
      - Never grabs:
          * the Dump Truck itself
          * any body tagged "autobot"
          * the player's vehicle
          * static/map bodies when detectable
          * excessively heavy bodies
      - All constraints/attachments are cleared on abort/manual/flipped.

    Loading approach:
      Teardown does not have a confirmed universal "pick up and parent" API in
      the pasted reference set. ConstrainPosition / ConstrainOrientation are
      therefore treated as UNCERTAIN and are NOT used.

      The safest supported-by-precedent method is the same pattern used in the
      pasted repairman.lua lift code:
        - remember body + offset
        - move the body kinematically with SetBodyTransform / SetBodyVelocity
        - release by forgetting the attachment

      SetBodyTransform and SetBodyVelocity are still flagged as API-UNCERTAIN
      in the final API list, but they have precedent in the supplied scripts.
      If they are unavailable in your build, the code falls back to gentle
      ApplyBodyImpulse pushes, which are less precise but safer.
]]

local Claim = Autobots.Claim
local Dump  = Autobots.Dump

local atan2 = math.atan2 or function(y, x)
    return math.atan(y, x)
end

---------------------------------------------------------------------------
-- TUNABLE CONSTANTS
---------------------------------------------------------------------------
local CFG = {
    -- Axis conventions. Flip these first if steering/crane looks mirrored.
    forwardSign = 1,
    steerSign   = -1,
    yawSign     = 1,

    -- Driving
    goToWreckDrive      = 0.38,
    maxSpeedGoToWreck   = 4.0,     -- m/s
    positionDrive       = 0.22,
    maxSpeedPosition    = 1.8,
    goToDumpDrive       = 0.34,
    maxSpeedGoToDump    = 3.6,
    reverseDrive        = -0.32,
    steerFullDeg        = 30,

    -- Arrival
    wreckArriveDist     = 8.0,
    dumpArriveDist      = 6.0,
    arriveMaxSpeed      = 1.0,
    positionSettle      = 0.8,

    -- Pathfinding: QueryPath throttled to 1-2 s
    pathInterval        = 1.5,
    pathMinInterval     = 1.0,
    pathMaxDist         = 250.0,
    pathTargetRadius    = 4.0,
    pointReachDist      = 2.5,

    -- Obstacle fan, wide clearance for a large truck
    rayInterval         = 0.20,
    avoidDist           = 7.0,
    slowDist            = 5.0,
    stopDist            = 3.0,
    sideDist            = 2.5,

    -- Stuck / retries
    stuckSpeed          = 0.20,
    stuckTime           = 4.5,
    reverseTime         = 1.8,
    maxRetries          = 3,

    -- Dump request scanning
    scanInterval        = 1.5,
    requestMaxAge       = 900.0,

    -- Claims
    claimTTL            = 120.0,
    claimRenew          = 10.0,

    -- Safety
    flipUpDot           = 0.20,
    flipTime            = 6.0,

    -- Wreck discovery
    wreckRadius         = 8.0,
    maxBodies           = 14,
    maxTotalMass        = 15000.0,  -- kg-ish cap for one trip
    maxBodyMass         = 5000.0,   -- skip individual ultra-heavy bodies
    bigPieceMass        = 350.0,    -- bodies >= this are crane-handled
    smallImpulsePerMass = 0.28,
    smallImpulseMax     = 900.0,
    smallSweepTime      = 5.0,
    pushInterval        = 0.45,

    -- Crane poses, degrees.
    -- Same style as repairman.lua:
    --   SetJointMotorTarget(joint, targetDeg, maxVel, strength)
    craneRest   = { yaw =   0, p1 =  55, p2 = -85, hook =   0 },
    craneReady  = { yaw =   0, p1 = -10, p2 =  20, hook =   0 },
    craneReach  = { yaw =   0, p1 = -35, p2 =  40, hook =  10 },
    craneLift   = { yaw =   0, p1 =  45, p2 = -40, hook =   0 },
    craneSwing  = { yaw =  95, p1 =   0, p2 =   0, hook =   0 },
    cranePlace  = { yaw =  95, p1 = -35, p2 =  40, hook =  15 },

    craneMotorVel   = 70,
    craneMotorForce = 3.0,

    -- Loading timing
    attachDist             = 1.35,
    loadingPhaseTimeout    = 12.0,
    liftTime               = 2.5,
    swingTime              = 3.0,
    lowerTime              = 3.0,
    releaseTime            = 0.6,
    maxCraneFails          = 4,
    kinematicRate          = 0.12,
    kinematicFallbackImpulse = 700.0,

    -- Bed / tailgate
    bedRest          = 0,
    bedTiltDeg       = 55,
    bedMotorVel      = 40,
    bedMotorForce    = 4.0,

    tailgateRest     = 0,
    tailgateOpenDeg  = -82,
    tailgateMotorVel = 50,
    tailgateMotorForce = 2.5,

    -- Bed interior load target, local to bed body.
    -- XML-UNCERTAIN: adjust if cargo spawns outside the visual bed.
    bedLocalLoadOffset = { 0.0, 0.75, -0.25 },
    bedCargoRadius     = 2.4,

    -- Cargo loss while driving
    cargoCheckInterval = 1.0,
    cargoEscapeDist    = 10.0,
    maxLostCargo       = 4,

    -- Dump spot selection
    dumpMinDist        = 80.0,
    dumpMaxDist        = 200.0,
    candidateTries     = 18,

    groundRayHeight    = 6.0,
    groundTolerance    = 1.5,
    maxGroundDiff      = 0.8,

    spotClearRadius    = 20.0,
    spotObstacleDist   = 12.0,
    spotVehicleDist    = 20.0,
    spotPlayerDist     = 20.0,

    -- Dumping
    dumpReverseTime    = 2.0,
    dumpAlignWait      = 0.5,
    dumpTiltWait       = 1.0,
    dumpSlideWait      = 4.0,
    dumpShakeInterval  = 0.70,
    maxDumpShakes      = 8,
    shakeImpulsePerMass = 0.22,
    shakeImpulseMax     = 800.0,
    bedLowerWait       = 3.0,

    -- Repeat trips for one dump request
    maxTripsPerRequest = 3,

    -- Cleanup / performance
    cleanupEnabled      = true,
    cleanupInterval     = 5.0,
    maxTrackedDumped    = 120,
    dumpedOldTime       = 300.0,

    -- Player interference
    playerWreckDist     = 5.0,

    -- Status lights
    ledIdle   = {0.20, 1.00, 0.30},  -- green
    ledLoad   = {1.00, 0.85, 0.20},  -- yellow
    ledCarry  = {1.00, 0.45, 0.05},  -- orange
    ledDump   = {0.25, 0.55, 1.00},  -- blue
    ledError  = {1.00, 0.15, 0.15},  -- red

    hudBaseY = 20,
}

---------------------------------------------------------------------------
-- STATE NAMES (one table, spec requirement)
---------------------------------------------------------------------------
local S = {
    IDLE          = "idle",
    GO_TO_WRECK   = "goToWreck",
    POSITION      = "position",
    LOADING       = "loading",
    GO_TO_DUMP    = "goToDumpSpot",
    DUMPING       = "dumping",
    CLEANUP       = "cleanup",
    REVERSE       = "reverse",
    ABORTED       = "aborted",
    DISABLED      = "disabled",
}

---------------------------------------------------------------------------
-- INSTANCE STATE
---------------------------------------------------------------------------
local state = {
    -- Handles
    veh = 0,
    body = 0,
    bed = 0,
    tailgate = 0,
    craneHook = 0,

    -- Joints
    jBed = 0,
    jTail = 0,
    jCraneYaw = 0,
    jCraneP1 = 0,
    jCraneP2 = 0,
    jCraneHook = 0,

    -- Lights
    ledIdle = 0,
    ledLoad = 0,
    ledCarry = 0,
    ledDump = 0,
    ledError = 0,

    -- Identity
    owner = "",
    hudIndex = 1,

    -- FSM
    st = S.IDLE,
    returnState = S.IDLE,
    wasManual = false,

    -- Current dump job
    job = nil,

    -- Pathing
    wp = nil,
    path = {},
    pathIndex = 1,
    pathDest = nil,
    pathDirty = false,
    lastPathQuery = -99,
    pathFail = 0,

    -- Driving safety
    lastSteer = 0,
    lowSpeedT = 0,
    reverseUntil = 0,
    retries = 0,
    flipT = 0,

    -- Loading
    loading = {
        phase = "idle",
        t = 0,
        bodies = {},
        big = {},
        small = {},
        cargo = {},
        attachedBody = nil,
        attachedOffset = {0, 0, 0},
        targetIndex = 1,
        totalMass = 0,
        remaining = 0,
        trips = 0,
        lost = 0,
        failures = 0,
    },

    -- Dumping
    dump = {
        phase = "idle",
        t = 0,
        spot = nil,
        shakes = 0,
    },

    -- Tracked dumped bodies for optional cleanup
    dumped = {},

    -- Cached obstacle rays
    avoid = {},

    -- Timers, created in init()
    scanT = nil,
    pathT = nil,
    rayT = nil,
    renewT = nil,
    cargoT = nil,
    cleanupT = nil,
    pushT = nil,

    lastT = 0,
}

local TIMER_KEYS = {
    "scanT",
    "pathT",
    "rayT",
    "renewT",
    "cargoT",
    "cleanupT",
    "pushT",
}

---------------------------------------------------------------------------
-- SMALL PURE HELPERS
---------------------------------------------------------------------------
local function clamp(v, lo, hi)
    if v < lo then return lo elseif v > hi then return hi end
    return v
end

local function toVec(p)
    if not p then return Vec(0, 0, 0) end
    return Vec(
        p.x or p[1] or 0,
        p.y or p[2] or 0,
        p.z or p[3] or 0
    )
end

local function getX(p) return p.x or p[1] or 0 end
local function getY(p) return p.y or p[2] or 0 end
local function getZ(p) return p.z or p[3] or 0 end

local function distXZ(a, b)
    local ax, az = getX(a), getZ(a)
    local bx, bz = getX(b), getZ(b)
    local dx, dz = ax - bx, az - bz
    return math.sqrt(dx * dx + dz * dz)
end

local function signedAngleXZ(from, to)
    local dot = getX(from) * getX(to) + getZ(from) * getZ(to)
    local crossY = getZ(from) * getX(to) - getX(from) * getZ(to)
    return math.deg(atan2(crossY, dot))
end

local function rotateXZ(v, deg)
    local r = math.rad(deg)
    local c, s = math.cos(r), math.sin(r)
    return Vec(
        getX(v) * c + getZ(v) * s,
        0,
        -getX(v) * s + getZ(v) * c
    )
end

local function lerpVec(a, b, k)
    k = clamp(k, 0, 1)
    return Vec(
        getX(a) + (getX(b) - getX(a)) * k,
        getY(a) + (getY(b) - getY(a)) * k,
        getZ(a) + (getZ(b) - getZ(a)) * k
    )
end

---------------------------------------------------------------------------
-- TRANSFORM / BODY HELPERS
---------------------------------------------------------------------------
local function selfT()
    if not state.body or state.body == 0 then return nil end
    local ok, t = pcall(GetBodyTransform, state.body)
    if ok then return t end
    return nil
end

local function selfPos()
    local t = selfT()
    if t and t.pos then return toVec(t.pos) end
    return Vec(0, 0, 0)
end

local function selfForward()
    local t = selfT()
    if not t then return Vec(0, 0, 1) end

    local ok, f = pcall(TransformToParentVec, t, Vec(0, 0, 1))
    if not ok or not f then return Vec(0, 0, 1) end

    f = Vec(getX(f) * CFG.forwardSign, 0, getZ(f) * CFG.forwardSign)
    if VecLength(f) < 1e-5 then return Vec(0, 0, 1) end
    return VecNormalize(f)
end

local function selfSpeed()
    if not state.body or state.body == 0 then return 0 end
    local ok, v = pcall(GetBodyVelocity, state.body)
    if not ok or not v then return 0 end
    return VecLength(v)
end

local function selfUpY()
    local t = selfT()
    if not t then return 1 end
    local ok, u = pcall(TransformToParentVec, t, Vec(0, 1, 0))
    if not ok or not u then return 1 end
    return getY(u)
end

local function vehPos(v)
    if not v or v == 0 then return nil end
    local ok, t = pcall(GetVehicleTransform, v)
    if not ok or not t or not t.pos then return nil end
    return toVec(t.pos)
end

local function playerPos()
    -- API-UNCERTAIN: GetPlayerTransform() existence/signature.
    if not GetPlayerTransform then return nil end
    local ok, t = pcall(GetPlayerTransform)
    if ok and t and t.pos then return toVec(t.pos) end
    return nil
end

local function bodyPos(b)
    if not b or b == 0 then return nil end
    if IsHandleValid and not IsHandleValid(b) then return nil end

    local ok, t = pcall(GetBodyTransform, b)
    if not ok or not t or not t.pos then return nil end
    return toVec(t.pos)
end

local function bodyMass(b)
    -- API-UNCERTAIN: GetBodyMass() existence/signature.
    if not GetBodyMass then return 100 end
    local ok, m = pcall(GetBodyMass, b)
    if ok and m and m > 0 then return m end
    return 100
end

local function isStaticBody(b)
    -- API-UNCERTAIN: IsBodyStatic / GetBodyType existence.
    if IsBodyStatic then
        local ok, v = pcall(IsBodyStatic, b)
        if ok then return v and true or false end
    end

    if GetBodyType then
        local ok, v = pcall(GetBodyType, b)
        if ok and v == "static" then return true end
    end

    -- Weak fallback: zero/negative mass is treated as static.
    return bodyMass(b) <= 0
end

local function isExcludedBody(b)
    if not b or b == 0 then return true end
    if IsHandleValid and not IsHandleValid(b) then return true end
    if isStaticBody(b) then return true end

    -- Body-level tag check, if supported.
    if HasTag then
        local ok, tagged = pcall(HasTag, b, "autobot")
        if ok and tagged then return true end
    end

    -- Vehicle-level checks.
    local v = 0
    if GetBodyVehicle then
        local ok, res = pcall(GetBodyVehicle, b)
        if ok then v = res or 0 end
    end

    if v and v ~= 0 then
        if v == state.veh then return true end

        if HasTag then
            local ok, tagged = pcall(HasTag, v, "autobot")
            if ok and tagged then return true end
        end

        if GetPlayerVehicle() == v then return true end
    end

    return false
end

---------------------------------------------------------------------------
-- STATUS LIGHTS
---------------------------------------------------------------------------
local function setStatus(which)
    local lights = {
        idle  = state.ledIdle,
        load  = state.ledLoad,
        carry = state.ledCarry,
        dump  = state.ledDump,
        error = state.ledError,
    }

    local colors = {
        idle  = CFG.ledIdle,
        load  = CFG.ledLoad,
        carry = CFG.ledCarry,
        dump  = CFG.ledDump,
        error = CFG.ledError,
    }

    for name, l in pairs(lights) do
        if l and l ~= 0 then
            if name == which then
                local c = colors[name]
                SetLightColor(l, c[1], c[2], c[3])
                SetLightIntensity(l, 2.0)
                SetLightEnabled(l, true)
            else
                SetLightEnabled(l, false)
            end
        end
    end
end

---------------------------------------------------------------------------
-- CRANE / BED / TAILGATE CONTROL
---------------------------------------------------------------------------
local function clearAttachment()
    state.loading.attachedBody = nil
    state.loading.attachedOffset = {0, 0, 0}
end

local function setCrane(pose)
    if state.jCraneYaw ~= 0 then
        SetJointMotorTarget(
            state.jCraneYaw,
            (pose.yaw or 0) * CFG.yawSign,
            CFG.craneMotorVel,
            CFG.craneMotorForce
        )
    end

    if state.jCraneP1 ~= 0 then
        SetJointMotorTarget(
            state.jCraneP1,
            pose.p1 or 0,
            CFG.craneMotorVel,
            CFG.craneMotorForce
        )
    end

    if state.jCraneP2 ~= 0 then
        SetJointMotorTarget(
            state.jCraneP2,
            pose.p2 or 0,
            CFG.craneMotorVel,
            CFG.craneMotorForce
        )
    end

    if state.jCraneHook ~= 0 then
        SetJointMotorTarget(
            state.jCraneHook,
            pose.hook or 0,
            CFG.craneMotorVel,
            CFG.craneMotorForce
        )
    end
end

local function setBed(angleDeg)
    if state.jBed ~= 0 then
        SetJointMotorTarget(
            state.jBed,
            angleDeg,
            CFG.bedMotorVel,
            CFG.bedMotorForce
        )
    end
end

local function setTailgate(angleDeg)
    if state.jTail ~= 0 then
        SetJointMotorTarget(
            state.jTail,
            angleDeg,
            CFG.tailgateMotorVel,
            CFG.tailgateMotorForce
        )
    end
end

local function restEquipment()
    clearAttachment()
    setCrane(CFG.craneRest)
    setBed(CFG.bedRest)
    setTailgate(CFG.tailgateRest)
end

local function hookWorldPos()
    if state.craneHook and state.craneHook ~= 0 then
        local p = bodyPos(state.craneHook)
        if p then return p end
    end

    -- Fallback approximation behind/above cab.
    local p = selfPos()
    local f = selfForward()
    return Vec(
        getX(p) + getX(f) * 2.5,
        getY(p) + 2.4,
        getZ(p) + getZ(f) * 2.5
    )
end

local function bedCenterWorld()
    if state.bed and state.bed ~= 0 then
        local ok, t = pcall(GetBodyTransform, state.bed)
        if ok and t and t.pos then
            local base = toVec(t.pos)
            local ok2, off = pcall(
                TransformToParentVec,
                t,
                Vec(
                    CFG.bedLocalLoadOffset[1],
                    CFG.bedLocalLoadOffset[2],
                    CFG.bedLocalLoadOffset[3]
                )
            )
            if ok2 and off then
                return VecAdd(base, toVec(off))
            end
            return base
        end
    end

    -- Fallback: above rear chassis.
    local p = selfPos()
    return Vec(getX(p), getY(p) + 1.2, getZ(p) - 2.0)
end

---------------------------------------------------------------------------
-- PATH MANAGEMENT (throttled QueryPath)
---------------------------------------------------------------------------
local function requestPath(dest)
    state.pathDest = dest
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

    local ok, p = pcall(
        QueryPath,
        selfPos(),
        dest,
        CFG.pathMaxDist,
        CFG.pathTargetRadius
    )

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
-- OBSTACLE FAN
---------------------------------------------------------------------------
local function updateAvoidance()
    local p = selfPos()
    local fwd = selfForward()
    local right = VecNormalize(VecCross(Vec(0, 1, 0), fwd))

    local function rayFrom(origin, dir, maxDist)
        local ok, hit, dist = pcall(QueryRaycast, origin, dir, maxDist)
        if ok and hit then return dist end
        return nil
    end

    local nose = VecAdd(p, VecScale(fwd, 2.5))
    nose[2] = getY(nose) + 0.6

    state.avoid.f  = rayFrom(nose, fwd, CFG.avoidDist)
    state.avoid.fl = rayFrom(nose, rotateXZ(fwd,  25), CFG.avoidDist)
    state.avoid.fr = rayFrom(nose, rotateXZ(fwd, -25), CFG.avoidDist)

    local oR = VecAdd(p, VecScale(right,  1.5))
    local oL = VecAdd(p, VecScale(right, -1.5))
    oR[2] = getY(oR) + 0.6
    oL[2] = getY(oL) + 0.6

    state.avoid.r = rayFrom(oR, right, CFG.sideDist)
    state.avoid.l = rayFrom(oL, VecScale(right, -1), CFG.sideDist)
end

---------------------------------------------------------------------------
-- DRIVING CORE
---------------------------------------------------------------------------
local function park(dt)
    if state.veh and state.veh ~= 0 then
        DriveVehicle(state.veh, 0, 0, 1, dt)
    end
end

local function enterReverse(t)
    state.returnState = state.st
    state.st = S.REVERSE
    state.reverseUntil = t + CFG.reverseTime
    state.retries = state.retries + 1
    state.lowSpeedT = 0
end

-- Drive toward a world point. Returns horizontal distance remaining.
local function driveTowards(point, driveBase, maxSpeed, dt, t)
    local pos = selfPos()
    local fwd = selfForward()
    local to = VecSub(point, pos)
    to[2] = 0

    local d = VecLength(to)
    local dir = d > 0.01 and VecScale(to, 1 / d) or fwd
    local ang = signedAngleXZ(fwd, dir)
    local a = math.abs(ang)

    local steer = clamp(ang / CFG.steerFullDeg, -1, 1) * CFG.steerSign
    local drive = driveBase * math.max(0.25, 1 - a / 120)

    if a > 100 then
        drive, steer = -0.28, -steer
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

    if av.l and av.l < 1.8 then
        steer = steer - 0.5 * CFG.steerSign
    end

    if av.r and av.r < 1.8 then
        steer = steer + 0.5 * CFG.steerSign
    end

    steer = clamp(steer, -1, 1)
    state.lastSteer = steer

    DriveVehicle(state.veh, drive, steer, 0, dt)

    if drive > 0.22 and selfSpeed() < CFG.stuckSpeed then
        state.lowSpeedT = state.lowSpeedT + dt
    else
        state.lowSpeedT = 0
    end

    if state.lowSpeedT > CFG.stuckTime then
        enterReverse(t)
    end

    return d
end

-- Follow cached path. Returns remaining distance to current target, or 0
-- when the path is consumed, or nil when there is no path/destination.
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

    return driveTowards(
        state.path[state.pathIndex],
        driveBase,
        maxSpeed,
        dt,
        t
    )
end

---------------------------------------------------------------------------
-- JOB / LOADING RESET
---------------------------------------------------------------------------
local function resetLoading()
    local trips = 0
    if state.job and state.job.trips then
        trips = state.job.trips
    end

    state.loading = {
        phase = "idle",
        t = 0,
        bodies = {},
        big = {},
        small = {},
        cargo = {},
        attachedBody = nil,
        attachedOffset = {0, 0, 0},
        targetIndex = 1,
        totalMass = 0,
        remaining = 0,
        trips = trips,
        lost = 0,
        failures = 0,
    }
end

local function resetDumpState()
    state.dump = {
        phase = "idle",
        t = 0,
        spot = nil,
        shakes = 0,
    }
end

---------------------------------------------------------------------------
-- ABORT / FINISH JOB
---------------------------------------------------------------------------
local function abortJob(reason, t)
    if state.job and state.job.id then
        Claim.Release(state.job.id, state.owner)
    end

    restEquipment()

    Autobots.Debug.print("dumptruck abort: " .. tostring(reason))

    state.job = nil
    state.path = {}
    state.pathDest = nil
    state.wp = nil
    state.retries = 0
    state.lowSpeedT = 0
    state.pathFail = 0

    resetLoading()
    resetDumpState()

    state.st = S.IDLE
    setStatus("idle")
end

---------------------------------------------------------------------------
-- DUMP REQUEST SELECTION
---------------------------------------------------------------------------
local function pickBestRequest(t)
    local p = selfPos()
    local best, bestScore = nil, nil

    for _, r in ipairs(Dump.ListOpen(t, CFG.requestMaxAge)) do
        local held = Claim.Owner(r.id, t)

        if not held or held == state.owner then
            local pos = toVec(r.position)

            -- If position is still zero and no source report exists, skip.
            if VecLength(pos) > 0.1 or (r.sourceReportId or "") ~= "" then
                local d = distXZ(p, pos)
                local age = t - (r.time or 0)
                if age < 0 then age = 0 end

                -- Oldest first, then nearest.
                local score = age * 10000 - d

                if not bestScore or score > bestScore then
                    best = r
                    bestScore = score
                end
            end
        end
    end

    return best
end

local function beginJob(r, t)
    state.job = {
        id             = r.id,
        position       = toVec(r.position),
        time           = r.time,
        reason         = r.reason,
        sourceReportId = r.sourceReportId,
        trips          = 0,
    }

    resetLoading()
    resetDumpState()

    state.st = S.GO_TO_WRECK
    state.retries = 0
    state.pathFail = 0
    state.lowSpeedT = 0

    if state.renewT then state.renewT:reset() end

    requestPath(state.job.position)
    setStatus("carry")

    Autobots.Toast.show(
        string.format("DUMP TRUCK: Heading to vehicle #%s", tostring(r.id)),
        4.0,
        CFG.ledCarry
    )
end

local function scanTick(t)
    if state.st ~= S.IDLE then return end

    local r = pickBestRequest(t)

    if r and Claim.Try(r.id, state.owner, t, CFG.claimTTL) then
        beginJob(r, t)
    end
end

---------------------------------------------------------------------------
-- WRECK DISCOVERY + LOAD CAP
---------------------------------------------------------------------------
local function findWreckBodies(center, radius)
    local raw = {}

    local function addItem(b)
        if isExcludedBody(b) then return end

        local bp = bodyPos(b)
        if not bp then return end

        if distXZ(bp, center) > radius then return end

        local m = bodyMass(b)
        if m > CFG.maxBodyMass then return end

        raw[#raw + 1] = {
            body = b,
            mass = m,
            pos = bp,
        }
    end

    -- Preferred: direct body query.
    -- API-UNCERTAIN: FindBodies(x,y,z,radius) existence/return shape.
    if FindBodies then
        local ok, res = pcall(FindBodies, getX(center), getY(center), getZ(center), radius)
        if ok and res then
            for _, b in ipairs(res) do
                addItem(b)
            end
        end
    end

    -- Fallback: whole vehicles near the request position.
    if #raw == 0 then
        local ok, vehicles = pcall(FindVehicles, "", true)
        if ok and vehicles then
            for _, v in ipairs(vehicles) do
                if v ~= state.veh then
                    local skip = false

                    if HasTag then
                        local okTag, tagged = pcall(HasTag, v, "autobot")
                        if okTag and tagged then skip = true end
                    end

                    if GetPlayerVehicle() == v then skip = true end

                    if not skip then
                        local vp = vehPos(v)
                        if vp and distXZ(vp, center) <= radius then
                            local okBody, b = pcall(GetVehicleBody, v)
                            if okBody and b and b ~= 0 then
                                addItem(b)
                            end
                        end
                    end
                end
            end
        end
    end

    -- Largest first.
    table.sort(raw, function(a, b)
        return a.mass > b.mass
    end)

    -- Apply caps.
    local accepted = {}
    local total = 0

    for _, item in ipairs(raw) do
        if #accepted >= CFG.maxBodies then
            break
        end

        if item.mass <= CFG.maxBodyMass and total + item.mass <= CFG.maxTotalMass then
            accepted[#accepted + 1] = item
            total = total + item.mass
        end
    end

    local remaining = #raw - #accepted
    return accepted, total, remaining
end

---------------------------------------------------------------------------
-- KINEMATIC CARGO MOVEMENT
---------------------------------------------------------------------------
-- API-UNCERTAIN: SetBodyTransform / SetBodyVelocity on dynamic bodies.
-- This follows the precedent in the pasted repairman.lua lift code.
local function kinematicMove(b, target, rate)
    if not b or b == 0 then return end

    local bp = bodyPos(b)
    if not bp then return end

    rate = clamp(rate or CFG.kinematicRate, 0.01, 0.35)

    local np = Vec(
        getX(bp) + (getX(target) - getX(bp)) * rate,
        getY(bp) + (getY(target) - getY(bp)) * rate,
        getZ(bp) + (getZ(target) - getZ(bp)) * rate
    )

    local moved = false

    if SetBodyTransform then
        local ok, t = pcall(GetBodyTransform, b)
        if ok and t then
            local okSet = pcall(SetBodyTransform, b, { pos = np, rot = t.rot })
            moved = okSet
        end
    end

    if SetBodyVelocity then
        pcall(SetBodyVelocity, b, 0, 0, 0)
    end

    -- Fallback if direct transform is unavailable: gentle impulse.
    if not moved and ApplyBodyImpulse then
        local dir = VecSub(np, bp)
        local len = VecLength(dir)
        if len > 0.01 then
            dir = VecNormalize(dir)
            local m = bodyMass(b)
            local strength = math.min(CFG.kinematicFallbackImpulse, m * 0.18)
            local imp = VecScale(dir, strength)

            pcall(
                ApplyBodyImpulse,
                b,
                getX(bp), getY(bp), getZ(bp),
                getX(imp), getY(imp), getZ(imp)
            )
        end
    end
end

---------------------------------------------------------------------------
-- SMALL DEBRIS PUSH
---------------------------------------------------------------------------
-- API-UNCERTAIN: ApplyBodyImpulse signature.
-- Positional form is used because drone.lua precedent uses it.
local function gentlePush(b, target)
    if not b or b == 0 then return end

    local bp = bodyPos(b)
    if not bp then return end

    local dir = VecSub(target, bp)
    dir[2] = 0

    local d = VecLength(dir)
    if d < 0.45 then return end

    dir = VecNormalize(dir)

    local m = bodyMass(b)
    local strength = math.min(CFG.smallImpulseMax, m * CFG.smallImpulsePerMass)

    -- Slight upward bias helps debris climb into the bed lip.
    local imp = VecScale(dir, strength)
    imp[2] = imp[2] + strength * 0.08

    if ApplyBodyImpulse then
        pcall(
            ApplyBodyImpulse,
            b,
            getX(bp), getY(bp), getZ(bp),
            getX(imp), getY(imp), getZ(imp)
        )
    end
end

---------------------------------------------------------------------------
-- LOADING PHASE HELPERS
---------------------------------------------------------------------------
local function loadingSkipCurrent(t)
    state.loading.failures = state.loading.failures + 1
    clearAttachment()
    setCrane(CFG.craneRest)

    if state.loading.failures >= CFG.maxCraneFails then
        abortJob("crane-stuck", t)
        return
    end

    state.loading.targetIndex = state.loading.targetIndex + 1
    state.loading.phase = "scan"
    state.loading.t = 0
end

local function beginLoading(t)
    if not state.job then return end

    state.st = S.LOADING
    setStatus("load")

    state.loading.phase = "scan"
    state.loading.t = 0
    state.loading.failures = 0
    state.loading.targetIndex = 1
    state.loading.cargo = {}
    state.loading.attachedBody = nil
    state.loading.attachedOffset = {0, 0, 0}

    local bodies, totalMass, remaining =
        findWreckBodies(state.job.position, CFG.wreckRadius)

    state.loading.bodies = bodies
    state.loading.totalMass = totalMass
    state.loading.remaining = remaining

    state.loading.big = {}
    state.loading.small = {}

    for _, item in ipairs(bodies) do
        if item.mass >= CFG.bigPieceMass then
            state.loading.big[#state.loading.big + 1] = item
        else
            state.loading.small[#state.loading.small + 1] = item
        end
    end

    Autobots.Toast.show(
        "DUMP TRUCK: Loading wreck",
        3.0,
        CFG.ledLoad
    )
end

---------------------------------------------------------------------------
-- DUMP SPOT VALIDATION
---------------------------------------------------------------------------
local function groundHeightAt(pos, offsetXZ)
    offsetXZ = offsetXZ or {0, 0}

    local origin = Vec(
        getX(pos) + (offsetXZ[1] or 0),
        getY(pos) + CFG.groundRayHeight,
        getZ(pos) + (offsetXZ[2] or 0)
    )

    local ok, hit, dist = pcall(QueryRaycast, origin, Vec(0, -1, 0), CFG.groundRayHeight + 6.0)

    if ok and hit and dist and dist > 0.2 and dist < CFG.groundRayHeight + 5.0 then
        return getY(origin) - dist
    end

    return nil
end

local function validateSpot(cand, truckPos, requestPos, usedSpots)
    local distReq = distXZ(cand, requestPos)

    -- Reachability.
    local reachable = false
    local okPath, p = pcall(
        QueryPath,
        truckPos,
        cand,
        CFG.pathMaxDist,
        CFG.pathTargetRadius
    )
    if okPath and p and #p >= 2 then
        reachable = true
    end

    -- Ground height / flatness.
    local groundOk = false
    local flatDiff = 99.0
    local centerGround = groundHeightAt(cand, {0, 0})

    if centerGround then
        groundOk = math.abs(centerGround - getY(cand)) < CFG.groundTolerance

        local diffs = {}
        local offsets = { {2,0}, {-2,0}, {0,2}, {0,-2} }

        for _, off in ipairs(offsets) do
            local gh = groundHeightAt(cand, off)
            if gh then
                diffs[#diffs + 1] = math.abs(gh - centerGround)
            else
                groundOk = false
            end
        end

        if #diffs > 0 then
            flatDiff = math.max(unpack(diffs))
        end
    end

    -- Horizontal clearance.
    local clearHits = 0
    for i = 0, 7 do
        local a = (i / 8) * 2 * math.pi
        local dir = Vec(math.cos(a), 0, math.sin(a))

        for _, h in ipairs({1.2, 2.5}) do
            local origin = Vec(getX(cand), getY(cand) + h, getZ(cand))
            local okRay, hit, dist = pcall(QueryRaycast, origin, dir, CFG.spotClearRadius)
            if okRay and hit and dist and dist < CFG.spotObstacleDist then
                clearHits = clearHits + 1
            end
        end
    end

    -- Nearby vehicles.
    local nearby = 0
    local okVeh, vehicles = pcall(FindVehicles, "", true)
    if okVeh and vehicles then
        for _, v in ipairs(vehicles) do
            if v ~= state.veh then
                local vp = vehPos(v)
                if vp and distXZ(vp, cand) < CFG.spotVehicleDist then
                    nearby = nearby + 1
                end
            end
        end
    end

    -- Player clearance.
    local pp = playerPos()
    local playerDist = pp and distXZ(pp, cand) or 999.0

    -- Preference for piling near previous dump spots.
    local usedDist = 999.0
    for _, s in ipairs(usedSpots) do
        local sv = toVec(s)
        local d = distXZ(sv, cand)
        if d < usedDist then usedDist = d end
    end

    local valid =
        reachable and
        groundOk and
        flatDiff <= CFG.maxGroundDiff and
        clearHits == 0 and
        nearby == 0 and
        playerDist >= CFG.spotPlayerDist and
        distReq >= CFG.dumpMinDist * 0.75 and
        distReq <= CFG.dumpMaxDist * 1.25

    local score = 0.0

    if reachable then
        score = score + 30.0
    else
        score = score - 50.0
    end

    if groundOk then
        score = score + 20.0 - flatDiff * 10.0
    else
        score = score - 40.0
    end

    score = score - clearHits * 5.0
    score = score - nearby * 20.0

    if playerDist < CFG.spotPlayerDist then
        score = score - (CFG.spotPlayerDist - playerDist) * 2.0
    end

    local ideal = (CFG.dumpMinDist + CFG.dumpMaxDist) * 0.5
    score = score - math.abs(distReq - ideal) / 5.0

    if usedDist < 40.0 then
        score = score + (40.0 - usedDist) * 0.5
    end

    return valid, score
end

local function pickDumpSpot(requestPos, t)
    local truckPos = selfPos()
    local usedSpots = Dump.GetSpots()

    local best, bestScore = nil, -1e9

    for i = 1, CFG.candidateTries do
        local cand

        -- Bias toward previous dump piles so debris accumulates.
        if #usedSpots > 0 and math.random() < 0.45 then
            local s = usedSpots[math.random(#usedSpots)]
            local ang = math.random() * 2 * math.pi
            local off = 5.0 + math.random() * 10.0
            cand = Vec(
                (s.x or s[1] or 0) + math.cos(ang) * off,
                getY(requestPos),
                (s.z or s[3] or 0) + math.sin(ang) * off
            )
        else
            local ang = math.random() * 2 * math.pi
            local dist = CFG.dumpMinDist +
                         math.random() * (CFG.dumpMaxDist - CFG.dumpMinDist)
            cand = Vec(
                getX(requestPos) + math.cos(ang) * dist,
                getY(requestPos),
                getZ(requestPos) + math.sin(ang) * dist
            )
        end

        local valid, score = validateSpot(cand, truckPos, requestPos, usedSpots)

        if score > bestScore then
            bestScore = score
            best = cand
        end

        if valid then
            return cand
        end
    end

    if best then
        return best
    end

    -- Last-resort fallback: 120 m from request in a random direction.
    local ang = math.random() * 2 * math.pi
    return Vec(
        getX(requestPos) + math.cos(ang) * 120.0,
        getY(requestPos),
        getZ(requestPos) + math.sin(ang) * 120.0
    )
end

---------------------------------------------------------------------------
-- FINISH LOADING -> GO TO DUMP
---------------------------------------------------------------------------
local function finishLoading(t)
    if not state.job then return end

    if #state.loading.cargo == 0 then
        if state.loading.remaining > 0 then
            -- Try once more immediately if bodies were found but not loaded.
            beginLoading(t)
        else
            Dump.MarkHandled(state.job.id)
            abortJob("nothing-loaded", t)
        end
        return
    end

    Autobots.Toast.show(
        string.format(
            "DUMP TRUCK: Loaded %d bodies",
            #state.loading.cargo
        ),
        3.0,
        CFG.ledLoad
    )

    state.dump.spot = pickDumpSpot(state.job.position, t)
    state.dump.phase = "align"
    state.dump.t = 0
    state.dump.shakes = 0

    state.st = S.GO_TO_DUMP
    requestPath(state.dump.spot)
    setStatus("carry")

    Autobots.Toast.show(
        "DUMP TRUCK: Cargo secured, heading to dump site",
        3.5,
        CFG.ledCarry
    )
end

---------------------------------------------------------------------------
-- LOADING TICK
---------------------------------------------------------------------------
local function loadingTick(dt, t)
    if not state.job then
        abortJob("no-job", t)
        return
    end

    if not Claim.Renew(state.job.id, state.owner, t, CFG.claimTTL) then
        abortJob("claim-lost", t)
        return
    end

    -- Player interference near the wreck.
    local pv = GetPlayerVehicle()
    if pv and pv ~= 0 and (not IsHandleValid or IsHandleValid(pv)) then
        local pp = vehPos(pv)
        if pp and distXZ(pp, state.job.position) < CFG.playerWreckDist then
            abortJob("player-near-wreck", t)
            return
        end
    end

    park(dt)

    local L = state.loading
    L.t = L.t + dt

    -----------------------------------------------------------------------
    -- SCAN / DISPATCH
    -----------------------------------------------------------------------
    if L.phase == "scan" then
        setCrane(CFG.craneRest)
        setBed(CFG.bedRest)
        setTailgate(CFG.tailgateRest)

        if #L.bodies == 0 then
            if L.t > 2.0 then
                Dump.MarkHandled(state.job.id)
                abortJob("wreck-empty", t)
            end
            return
        end

        if #L.big > 0 and L.targetIndex <= #L.big then
            L.phase = "approachHook"
            L.t = 0
        elseif #L.small > 0 then
            L.phase = "pushSmall"
            L.t = 0
        else
            L.phase = "done"
            L.t = 0
        end

    -----------------------------------------------------------------------
    -- APPROACH HOOK
    -----------------------------------------------------------------------
    elseif L.phase == "approachHook" then
        local item = L.big[L.targetIndex]

        if not item or not item.body or item.body == 0 or
           (IsHandleValid and not IsHandleValid(item.body)) then
            loadingSkipCurrent(t)
            return
        end

        setCrane(CFG.craneReach)

        local hook = hookWorldPos()
        local bp = bodyPos(item.body)

        if bp and VecLength(VecSub(hook, bp)) < CFG.attachDist then
            L.attachedBody = item.body
            L.attachedOffset = VecSub(bp, hook)
            L.phase = "lift"
            L.t = 0
        elseif L.t > CFG.loadingPhaseTimeout then
            loadingSkipCurrent(t)
        end

    -----------------------------------------------------------------------
    -- LIFT
    -----------------------------------------------------------------------
    elseif L.phase == "lift" then
        if not L.attachedBody or L.attachedBody == 0 or
           (IsHandleValid and not IsHandleValid(L.attachedBody)) then
            loadingSkipCurrent(t)
            return
        end

        setCrane(CFG.craneLift)

        local hook = hookWorldPos()
        local bed = bedCenterWorld()
        local desired = VecAdd(hook, toVec(L.attachedOffset))
        desired[2] = math.max(getY(desired), getY(bed) + 0.8)

        kinematicMove(L.attachedBody, desired, 0.12)

        if L.t > CFG.liftTime then
            L.phase = "swing"
            L.t = 0
        end

    -----------------------------------------------------------------------
    -- SWING OVER BED
    -----------------------------------------------------------------------
    elseif L.phase == "swing" then
        if not L.attachedBody or L.attachedBody == 0 or
           (IsHandleValid and not IsHandleValid(L.attachedBody)) then
            loadingSkipCurrent(t)
            return
        end

        setCrane(CFG.craneSwing)

        local hook = hookWorldPos()
        local bed = bedCenterWorld()
        local atHook = VecAdd(hook, toVec(L.attachedOffset))
        local k = clamp(L.t / CFG.swingTime, 0, 0.75)
        local desired = lerpVec(atHook, bed, k)

        kinematicMove(L.attachedBody, desired, 0.10)

        if L.t > CFG.swingTime then
            L.phase = "lower"
            L.t = 0
        end

    -----------------------------------------------------------------------
    -- LOWER INTO BED
    -----------------------------------------------------------------------
    elseif L.phase == "lower" then
        if not L.attachedBody or L.attachedBody == 0 or
           (IsHandleValid and not IsHandleValid(L.attachedBody)) then
            loadingSkipCurrent(t)
            return
        end

        setCrane(CFG.cranePlace)

        local bed = bedCenterWorld()
        kinematicMove(L.attachedBody, bed, 0.10)

        local bp = bodyPos(L.attachedBody)
        local close = bp and VecLength(VecSub(bp, bed)) < 0.65

        if close or L.t > CFG.lowerTime then
            L.phase = "release"
            L.t = 0
        end

    -----------------------------------------------------------------------
    -- RELEASE
    -----------------------------------------------------------------------
    elseif L.phase == "release" then
        if L.attachedBody and L.attachedBody ~= 0 then
            L.cargo[#L.cargo + 1] = L.attachedBody
        end

        clearAttachment()
        setCrane(CFG.craneRest)

        L.targetIndex = L.targetIndex + 1
        L.phase = "scan"
        L.t = 0

    -----------------------------------------------------------------------
    -- SMALL DEBRIS SWEEP
    -----------------------------------------------------------------------
    elseif L.phase == "pushSmall" then
        setCrane(CFG.craneRest)
        setBed(CFG.bedRest)
        setTailgate(CFG.tailgateRest)

        local bed = bedCenterWorld()

        if state.pushT and state.pushT:ready() then
            for _, item in ipairs(L.small) do
                if item.body and item.body ~= 0 and
                   (not IsHandleValid or IsHandleValid(item.body)) then
                    gentlePush(item.body, bed)
                end
            end
        end

        if L.t > CFG.smallSweepTime then
            for _, item in ipairs(L.small) do
                if item.body and item.body ~= 0 and
                   (not IsHandleValid or IsHandleValid(item.body)) then
                    L.cargo[#L.cargo + 1] = item.body
                end
            end

            L.phase = "done"
            L.t = 0
        end

    -----------------------------------------------------------------------
    -- DONE
    -----------------------------------------------------------------------
    elseif L.phase == "done" then
        finishLoading(t)

    -----------------------------------------------------------------------
    -- EMPTY / UNKNOWN
    -----------------------------------------------------------------------
    else
        L.phase = "scan"
        L.t = 0
    end
end

---------------------------------------------------------------------------
-- STATE: GO TO WRECK
---------------------------------------------------------------------------
local function goToWreckTick(dt, t)
    if not state.job then
        abortJob("no-job", t)
        return
    end

    if not Claim.Renew(state.job.id, state.owner, t, CFG.claimTTL) then
        abortJob("claim-lost", t)
        return
    end

    -- If another bot already handled the request, stop.
    if HasKey and GetBool then
        local key = Dump.PREFIX .. state.job.id .. ".handled"
        if HasKey(key) and GetBool(key) then
            abortJob("request-handled", t)
            return
        end
    end

    updatePath(state.job.position, t)
    followPath(dt, CFG.goToWreckDrive, CFG.maxSpeedGoToWreck, t)

    local d = distXZ(selfPos(), state.job.position)

    if d <= CFG.wreckArriveDist and selfSpeed() < CFG.arriveMaxSpeed then
        state.st = S.POSITION
        state.loading.t = 0
        return
    end

    if state.retries > CFG.maxRetries and d > CFG.wreckArriveDist * 2.0 then
        abortJob("wreck-unreachable", t)
    end
end

---------------------------------------------------------------------------
-- STATE: POSITION
---------------------------------------------------------------------------
local function positionTick(dt, t)
    park(dt)

    state.loading.t = state.loading.t + dt

    setCrane(CFG.craneReady)
    setBed(CFG.bedRest)
    setTailgate(CFG.tailgateRest)

    if state.loading.t > CFG.positionSettle then
        beginLoading(t)
    end
end

---------------------------------------------------------------------------
-- CARGO ESCAPE CHECK
---------------------------------------------------------------------------
local function checkCargoEscaped(t)
    if not state.job then return end

    local bed = bedCenterWorld()
    local newCargo = {}
    local lost = 0

    for _, b in ipairs(state.loading.cargo) do
        if b and b ~= 0 and (not IsHandleValid or IsHandleValid(b)) then
            local bp = bodyPos(b)
            if bp and distXZ(bp, bed) <= CFG.cargoEscapeDist then
                newCargo[#newCargo + 1] = b
            else
                lost = lost + 1
            end
        else
            lost = lost + 1
        end
    end

    state.loading.cargo = newCargo

    if lost > 0 then
        state.loading.lost = state.loading.lost + lost

        if state.loading.lost <= CFG.maxLostCargo then
            state.st = S.GO_TO_WRECK
            requestPath(state.job.position)
            setStatus("carry")

            Autobots.Toast.show(
                "DUMP TRUCK: Cargo lost, returning to wreck",
                3.5,
                CFG.ledLoad
            )
        else
            Dump.MarkHandled(state.job.id)
            abortJob("cargo-lost", t)
        end
    end
end

---------------------------------------------------------------------------
-- STATE: GO TO DUMP SPOT
---------------------------------------------------------------------------
local function goToDumpTick(dt, t)
    if not state.job or not state.dump.spot then
        abortJob("no-dump-spot", t)
        return
    end

    if not Claim.Renew(state.job.id, state.owner, t, CFG.claimTTL) then
        abortJob("claim-lost", t)
        return
    end

    if state.cargoT and state.cargoT:ready() then
        checkCargoEscaped(t)
        if state.st ~= S.GO_TO_DUMP then return end
    end

    updatePath(state.dump.spot, t)
    followPath(dt, CFG.goToDumpDrive, CFG.maxSpeedGoToDump, t)

    local d = distXZ(selfPos(), state.dump.spot)

    if d <= CFG.dumpArriveDist and selfSpeed() < CFG.arriveMaxSpeed then
        state.st = S.DUMPING
        state.dump.phase = "align"
        state.dump.t = 0
        state.dump.shakes = 0
        setStatus("dump")

        Autobots.Toast.show(
            "DUMP TRUCK: Dumping cargo",
            3.0,
            CFG.ledDump
        )
    end

    if state.pathFail > CFG.maxRetries and d > 25.0 then
        abortJob("dump-unreachable", t)
    end
end

---------------------------------------------------------------------------
-- DUMPING HELPERS
---------------------------------------------------------------------------
local function countCargoInBed()
    local bed = bedCenterWorld()
    local n = 0

    for _, b in ipairs(state.loading.cargo) do
        if b and b ~= 0 and (not IsHandleValid or IsHandleValid(b)) then
            local bp = bodyPos(b)
            if bp and
               distXZ(bp, bed) < CFG.bedCargoRadius and
               math.abs(getY(bp) - getY(bed)) < 3.0 then
                n = n + 1
            end
        end
    end

    return n
end

local function shakeCargo()
    local rear = VecScale(selfForward(), -1)
    local upBias = Vec(0, 0.35, 0)
    local dir = VecNormalize(VecAdd(rear, upBias))

    for _, b in ipairs(state.loading.cargo) do
        if b and b ~= 0 and (not IsHandleValid or IsHandleValid(b)) then
            local bp = bodyPos(b)
            if bp then
                local m = bodyMass(b)
                local strength = math.min(
                    CFG.shakeImpulseMax,
                    m * CFG.shakeImpulsePerMass
                )

                local imp = VecScale(dir, strength)

                if ApplyBodyImpulse then
                    pcall(
                        ApplyBodyImpulse,
                        b,
                        getX(bp), getY(bp), getZ(bp),
                        getX(imp), getY(imp), getZ(imp)
                    )
                end
            end
        end
    end
end

local function pruneDumped(t)
    if not CFG.cleanupEnabled then return end

    -- Cap tracked list.
    while #state.dumped > CFG.maxTrackedDumped do
        local e = table.remove(state.dumped, 1)
        if e and e.body and e.body ~= 0 and DeleteBody then
            -- API-UNCERTAIN: DeleteBody() existence/signature.
            pcall(DeleteBody, e.body)
        end
    end

    -- Remove old tracked dumped bodies.
    for i = #state.dumped, 1, -1 do
        local e = state.dumped[i]
        local old = (t - (e.time or 0)) > CFG.dumpedOldTime

        if old then
            if e.body and e.body ~= 0 and DeleteBody then
                pcall(DeleteBody, e.body)
            end
            table.remove(state.dumped, i)
        elseif e.body and e.body ~= 0 and IsHandleValid and not IsHandleValid(e.body) then
            table.remove(state.dumped, i)
        end
    end
end

---------------------------------------------------------------------------
-- STATE: DUMPING
---------------------------------------------------------------------------
local function dumpTick(dt, t)
    if not state.job then
        abortJob("no-job", t)
        return
    end

    state.dump.t = state.dump.t + dt
    local D = state.dump

    if D.phase == "align" then
        park(dt)
        setCrane(CFG.craneRest)
        setBed(CFG.bedRest)
        setTailgate(CFG.tailgateRest)

        if D.t > CFG.dumpAlignWait then
            D.phase = "reverse"
            D.t = 0
        end

    elseif D.phase == "reverse" then
        -- Back up slightly so the rear is closer to the pile area.
        DriveVehicle(state.veh, CFG.reverseDrive, 0, 0, dt)

        if D.t > CFG.dumpReverseTime then
            D.phase = "tilt"
            D.t = 0
        end

    elseif D.phase == "tilt" then
        park(dt)
        setBed(CFG.bedTiltDeg)
        setTailgate(CFG.tailgateOpenDeg)

        if D.t > CFG.dumpTiltWait then
            D.phase = "slide"
            D.t = 0
        end

    elseif D.phase == "slide" then
        park(dt)

        if countCargoInBed() == 0 then
            D.phase = "lower"
            D.t = 0
        elseif D.t > CFG.dumpSlideWait then
            D.phase = "shake"
            D.t = 0
        end

    elseif D.phase == "shake" then
        park(dt)

        if state.cleanupT and false then end -- placeholder to keep timer list consistent

        if D.t > CFG.dumpShakeInterval then
            shakeCargo()
            D.shakes = D.shakes + 1
            D.t = 0
        end

        if countCargoInBed() == 0 or D.shakes >= CFG.maxDumpShakes then
            D.phase = "lower"
            D.t = 0
        end

    elseif D.phase == "lower" then
        park(dt)
        setBed(CFG.bedRest)
        setTailgate(CFG.tailgateRest)

        if D.t > CFG.bedLowerWait then
            D.phase = "verify"
            D.t = 0
        end

    elseif D.phase == "verify" then
        park(dt)

        -- Track dumped bodies for optional cleanup.
        for _, b in ipairs(state.loading.cargo) do
            if b and b ~= 0 then
                state.dumped[#state.dumped + 1] = {
                    body = b,
                    time = t,
                }
            end
        end

        state.loading.cargo = {}

        if D.spot then
            Dump.AddSpot(D.spot)
        end

        -- More wreck remains? Return for another trip.
        if state.loading.remaining > 0 and
           (state.job.trips + 1) < CFG.maxTripsPerRequest and
           Claim.Renew(state.job.id, state.owner, t, CFG.claimTTL) then

            state.job.trips = state.job.trips + 1
            resetLoading()

            state.st = S.GO_TO_WRECK
            requestPath(state.job.position)
            setStatus("carry")

            Autobots.Toast.show(
                "DUMP TRUCK: More wreck remains, returning",
                3.5,
                CFG.ledCarry
            )

            return
        end

        -- Otherwise complete the request.
        Dump.MarkHandled(state.job.id)

        Autobots.Toast.show(
            "DUMP TRUCK: Dump complete",
            4.0,
            CFG.ledIdle
        )

        state.st = S.CLEANUP
        D.phase = "done"
        D.t = 0

    else
        state.st = S.CLEANUP
        D.phase = "done"
        D.t = 0
    end
end

---------------------------------------------------------------------------
-- STATE: CLEANUP
---------------------------------------------------------------------------
local function cleanupTick(dt, t)
    park(dt)

    state.dump.t = state.dump.t + dt

    if state.cleanupT and state.cleanupT:ready() then
        pruneDumped(t)
    end

    if state.dump.t > 0.5 then
        state.job = nil
        resetLoading()
        resetDumpState()
        restEquipment()
        state.st = S.IDLE
        setStatus("idle")
    end
end

---------------------------------------------------------------------------
-- STATE: REVERSE
---------------------------------------------------------------------------
local function reverseTick(dt, t)
    DriveVehicle(state.veh, CFG.reverseDrive, -state.lastSteer, 0, dt)

    if t >= state.reverseUntil then
        if state.retries > CFG.maxRetries then
            if state.job then
                abortJob("unreachable", t)
            else
                state.path = {}
                state.pathDest = nil
                state.retries = 0
                state.st = S.IDLE
                setStatus("idle")
            end
        else
            state.pathDirty = true

            if state.returnState == S.LOADING then
                restEquipment()
            end

            state.st = state.returnState
        end
    end
end

---------------------------------------------------------------------------
-- DEBUG JOINT ANGLE READER
---------------------------------------------------------------------------
local function jointAngle(j)
    if not j or j == 0 then return 0 end

    -- API-UNCERTAIN: GetJointValue() existence/signature.
    if GetJointValue then
        local ok, v = pcall(GetJointValue, j)
        if ok and v then return v end
    end

    return 0
end

---------------------------------------------------------------------------
-- INIT
---------------------------------------------------------------------------
function init()
    state.body = FindBody("chassis")

    if state.body and state.body ~= 0 then
        local ok, v = pcall(GetBodyVehicle, state.body)
        if ok then state.veh = v or 0 end
    end

    if not state.veh or state.veh == 0 then
        state.veh = FindVehicle("dumptruck")
        if state.veh and state.veh ~= 0 then
            local ok, b = pcall(GetVehicleBody, state.veh)
            if ok then state.body = b or 0 end
        end
    end

    if not state.veh or state.veh == 0 then
        Autobots.Toast.show(
            "DUMP TRUCK: init failed (no vehicle handle)",
            5.0,
            CFG.ledError
        )
        return
    end

    state.bed       = FindBody("bed")
    state.tailgate  = FindBody("tailgate")
    state.craneHook = FindBody("crane_hook")

    state.jBed       = FindJoint("bed_hinge")
    state.jTail      = FindJoint("tailgate_hinge")
    state.jCraneYaw  = FindJoint("crane_yaw")
    state.jCraneP1   = FindJoint("crane_p1")
    state.jCraneP2   = FindJoint("crane_p2")
    state.jCraneHook = FindJoint("crane_hook")

    state.ledIdle   = FindLight("led_idle")
    state.ledLoad   = FindLight("led_load")
    state.ledCarry  = FindLight("led_carry")
    state.ledDump   = FindLight("led_dump")
    state.ledError  = FindLight("led_error")

    local n = GetInt("level.autobots.dumptruckCount") + 1
    SetInt("level.autobots.dumptruckCount", n)
    state.hudIndex = n

    math.randomseed(math.floor(GetTime() * 1000) + n * 8191)

    state.owner = string.format(
        "dt%d_%d_%d",
        n,
        math.floor(GetTime() * 1000),
        math.random(1000, 9999)
    )

    state.scanT   = Autobots.MakeTimer(CFG.scanInterval)
    state.pathT   = Autobots.MakeTimer(CFG.pathInterval)
    state.rayT    = Autobots.MakeTimer(CFG.rayInterval)
    state.renewT  = Autobots.MakeTimer(CFG.claimRenew)
    state.cargoT  = Autobots.MakeTimer(CFG.cargoCheckInterval)
    state.cleanupT = Autobots.MakeTimer(CFG.cleanupInterval)
    state.pushT   = Autobots.MakeTimer(CFG.pushInterval)

    -- Stagger multiple dump trucks.
    state.scanT.last = -math.random() * CFG.scanInterval
    state.pathT.last = -math.random() * CFG.pathInterval

    restEquipment()
    setStatus("idle")

    Autobots.Toast.show(
        "DUMP TRUCK online (AI loading/dumping). Enter vehicle for manual control.",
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

    local t = GetTime()
    state.lastT = t

    for _, k in ipairs(TIMER_KEYS) do
        if state[k] then state[k]:update(t) end
    end

    -- Debug toggle. TODO: verify raw-key input identifiers ("f9").
    if InputPressed and InputPressed("f9") then
        Autobots.Debug.toggle()
    end

    if HasKey and HasKey("level.autobots.debug") then
        Autobots.Debug.enabled = GetBool("level.autobots.debug")
    end

    -----------------------------------------------------------------------
    -- MANUAL MODE: player in the Dump Truck -> AI fully yields.
    -----------------------------------------------------------------------
    local manual = (GetPlayerVehicle() == state.veh)

    if manual then
        if not state.wasManual then
            if state.job and state.job.id then
                Claim.Release(state.job.id, state.owner)
            end

            restEquipment()
            state.job = nil
            resetLoading()
            resetDumpState()
            state.path = {}
            state.pathDest = nil
            state.st = S.IDLE
            setStatus("idle")

            Autobots.Toast.show(
                "DUMP TRUCK: manual control. Exit vehicle to resume AI.",
                3.0,
                CFG.ledLoad
            )
        end

        state.wasManual = true
        return

    elseif state.wasManual then
        state.wasManual = false
        setStatus("idle")

        Autobots.Toast.show(
            "DUMP TRUCK: AI control resumed.",
            2.5,
            CFG.ledIdle
        )
    end

    -----------------------------------------------------------------------
    -- SAFETY: flipped / destroyed.
    -----------------------------------------------------------------------
    if selfUpY() < CFG.flipUpDot then
        state.flipT = state.flipT + dt
    else
        state.flipT = 0
    end

    local health = Autobots.GetVehicleHealth(state.veh)

    if state.st ~= S.DISABLED and
       (state.flipT > CFG.flipTime or health <= 0.05) then

        if state.job and state.job.id then
            Claim.Release(state.job.id, state.owner)
        end

        restEquipment()
        state.job = nil
        resetLoading()
        resetDumpState()
        state.st = S.DISABLED
        setStatus("error")

        Autobots.Toast.show(
            "DUMP TRUCK: fault (flipped/destroyed) - AI halted.",
            4.0,
            CFG.ledError
        )
    end

    if state.st == S.DISABLED then
        park(dt)
        return
    end

    -----------------------------------------------------------------------
    -- THROTTLED OBSTACLE FAN.
    -----------------------------------------------------------------------
    if state.rayT and state.rayT:ready() then
        updateAvoidance()
    end

    -----------------------------------------------------------------------
    -- STATE DISPATCH.
    -----------------------------------------------------------------------
    if state.st == S.IDLE then
        if state.scanT and state.scanT:ready() then
            scanTick(t)
        end

        if not state.job then
            restEquipment()
        end

        park(dt)

    elseif state.st == S.GO_TO_WRECK then
        goToWreckTick(dt, t)

    elseif state.st == S.POSITION then
        positionTick(dt, t)

    elseif state.st == S.LOADING then
        loadingTick(dt, t)

    elseif state.st == S.GO_TO_DUMP then
        goToDumpTick(dt, t)

    elseif state.st == S.DUMPING then
        dumpTick(dt, t)

    elseif state.st == S.CLEANUP then
        cleanupTick(dt, t)

    elseif state.st == S.REVERSE then
        reverseTick(dt, t)

    else
        state.st = S.IDLE
        setStatus("idle")
        park(dt)
    end

    -----------------------------------------------------------------------
    -- DEBUG WORLD OVERLAY.
    -----------------------------------------------------------------------
    if Autobots.Debug.enabled then
        if state.job and state.job.position then
            Autobots.Debug.cross(
                {x=getX(state.job.position), y=getY(state.job.position), z=getZ(state.job.position)},
                0.8,
                {1, 0.2, 0.2}
            )
        end

        if state.dump.spot then
            Autobots.Debug.cross(
                {x=getX(state.dump.spot), y=getY(state.dump.spot), z=getZ(state.dump.spot)},
                0.8,
                {0.2, 0.8, 1}
            )
        end

        for i = state.pathIndex, #state.path - 1 do
            local a, b = state.path[i], state.path[i + 1]
            Autobots.Debug.line(
                {x=getX(a), y=getY(a), z=getZ(a)},
                {x=getX(b), y=getY(b), z=getZ(b)},
                {0, 1, 1}
            )
        end

        local hook = hookWorldPos()
        Autobots.Debug.cross(
            {x=getX(hook), y=getY(hook), z=getZ(hook)},
            0.35,
            {1, 1, 0}
        )

        local bed = bedCenterWorld()
        Autobots.Debug.cross(
            {x=getX(bed), y=getY(bed), z=getZ(bed)},
            0.45,
            {0, 1, 0}
        )

        Autobots.Debug.print(string.format(
            "dt%d st=%s job=%s cargo=%d/%d rem=%d spot=%s bed=%.1f crane=%.1f/%.1f/%.1f",
            state.hudIndex,
            state.st,
            state.job and state.job.id or "none",
            #state.loading.cargo,
            #state.loading.bodies,
            state.loading.remaining,
            state.dump.spot and string.format(
                "(%.1f,%.1f,%.1f)",
                getX(state.dump.spot),
                getY(state.dump.spot),
                getZ(state.dump.spot)
            ) or "none",
            jointAngle(state.jBed),
            jointAngle(state.jCraneYaw),
            jointAngle(state.jCraneP1),
            jointAngle(state.jCraneP2)
        ))
    end
end

---------------------------------------------------------------------------
-- DRAW
---------------------------------------------------------------------------
function draw(dt)
    Autobots.Toast.draw(dt)

    if not state.veh or state.veh == 0 then return end

    UiPush()
        UiTranslate(20, CFG.hudBaseY + (state.hudIndex - 1) * 88)
        UiAlign("left top")
        UiFont("bold.ttf", 16)
        UiColor(1, 1, 1, 0.9)

        UiText(string.format(
            "DUMP TRUCK %d: %s%s",
            state.hudIndex,
            state.st,
            state.wasManual and " (manual)" or ""
        ))

        UiFont("regular.ttf", 13)

        if state.job then
            UiTranslate(0, 18)
            UiColor(1, 0.85, 0.2, 0.9)
            UiText(string.format(
                "REQUEST #%s | reason=%s | trip=%d",
                tostring(state.job.id),
                tostring(state.job.reason),
                state.job.trips or 0
            ))
        end

        if state.st == S.LOADING then
            UiTranslate(0, 18)
            UiColor(1, 0.85, 0.2, 0.9)

            local loaded = #state.loading.cargo
            local total = #state.loading.bodies
            if total == 0 then total = loaded end

            UiText(string.format(
                "Loaded %d/%d%s",
                loaded,
                total,
                state.loading.remaining > 0 and
                    string.format(" (more: %d)", state.loading.remaining) or ""
            ))

            UiTranslate(0, 16)
            UiColor(0.15, 0.15, 0.15, 0.7)
            UiRect(180, 8)
            UiColor(1, 0.85, 0.2, 0.95)
            UiRect(180 * clamp(loaded / math.max(1, total), 0, 1), 8)
        end

        if state.st == S.GO_TO_DUMP and state.dump.spot then
            UiTranslate(0, 18)
            UiColor(1, 0.45, 0.05, 0.9)
            UiText(string.format(
                "HAULING TO (%.0f, %.0f, %.0f)",
                getX(state.dump.spot),
                getY(state.dump.spot),
                getZ(state.dump.spot)
            ))
        end

        if state.st == S.DUMPING then
            UiTranslate(0, 18)
            UiColor(0.25, 0.55, 1.0, 0.9)
            UiText(string.format(
                "DUMP PHASE: %s | cargo in bed: %d",
                state.dump.phase,
                countCargoInBed()
            ))
        end
    UiPop()
end