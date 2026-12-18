--[[
    AutoBots - Scout rover behavior (bots/scout.lua)

    State machine:
        roam -> scan -> approach -> shockwave -> diagnose -> report -> roam
        (+ reverse sub-state, + disabled fault state, manual override)

    Communication: registry ONLY (lib/common.lua report system + claims).
    Physics/driving runs in tick(dt); UI runs in draw(dt).

    Compatibility: upgrades Drone reports via Report.PostScoutReport().
]]

#include "../lib/common.lua"   -- Teardown preprocessor include (per-state)

local Report = Autobots.Report
local atan2  = math.atan2 or function(y, x) return math.atan(y, x) end

---------------------------------------------------------------------------
-- TUNABLE CONSTANTS
---------------------------------------------------------------------------
local CFG = {
    -- Axis conventions (flip these first if behavior looks mirrored):
    forwardSign = 1,     -- forward = local +Z * forwardSign
    steerSign   = -1,    -- positive DriveVehicle steer assumed = left
    yawSign     = 1,     -- turret yaw motor direction

    -- Driving
    roamDrive        = 0.55,
    approachDrive    = 0.50,
    reverseDrive     = -0.50,
    maxSpeedRoam     = 6.0,   -- m/s
    maxSpeedApproach = 4.0,
    steerFullDeg     = 40,    -- angle error mapped to full steering lock

    -- Scanning (staggered, never per-frame)
    scanInterval = 1.0,
    scanRadius   = 35.0,
    minScore     = 0.25,      -- ignore trivially-close-to-healthy noise

    -- Pathfinding: QueryPath throttled to >= 1.0 s, normally 1.75 s
    pathInterval     = 1.75,
    pathMinInterval  = 1.0,
    pathMaxDist      = 150.0,
    pathTargetRadius = 2.0,
    pointReachDist   = 1.4,

    -- Roaming waypoints
    wpInterval  = 9.0,
    wpMinDist   = 15.0,
    wpMaxDist   = 40.0,
    wpReachDist = 3.0,

    -- Obstacle avoidance (raycast fan, throttled)
    rayInterval = 0.15,
    avoidDist   = 4.0,
    slowDist    = 3.0,
    stopDist    = 1.6,
    sideDist    = 1.5,

    -- Stuck / retries
    stuckSpeed  = 0.3,
    stuckTime   = 3.0,
    reverseTime = 1.2,
    maxRetries  = 3,

    -- Approach + diagnosis
    standoff        = 5.0,    -- park 4-6 m from the target
    arriveDist      = 6.0,
    arriveMaxSpeed  = 1.5,
    shockwaveTime   = 1.2,
    shockwaveRadius = 6.0,
    ringSegments    = 24,
    diagnoseTime    = 10.0,   -- the 10-second full diagnosis
    sampleInterval  = 0.5,
    reportTime      = 0.8,    -- blue "sending" light duration
    targetMoveAbort = 8.0,    -- target drove away -> abort
    targetStillSpeed  = 0.2,
    targetFlipUpDot   = 0.5,  -- ~60 deg tilt counts as flipped

    -- Reports / claims
    cooldown    = 60.0,
    abortBackoff = 15.0,
    claimTTL    = 45.0,
    claimRenew  = 5.0,

    -- Safety
    flipUpDot = 0.2,
    flipTime  = 5.0,

    -- Turret
    turretInterval   = 0.15,
    turretSweepDeg   = 60,
    turretSweepSpeed = 40,    -- deg/s sweep
    turretMotorVel   = 120,   -- motor max velocity (units flagged in notes)
    turretMotorForce = 2,
    turretPitchMin   = -30,
    turretPitchMax   = 15,

    -- Sound: TODO - point at a verified vanilla .ogg (e.g. "valuable.ogg").
    -- Left empty (disabled) so nothing errors on an unverified path.
    scanSound = "",

    -- Status light colors
    ledRoam   = {0.20, 1.00, 0.30},  -- green
    ledBusy   = {1.00, 0.85, 0.20},  -- yellow
    ledError  = {1.00, 0.15, 0.15},  -- red
    ledReport = {0.25, 0.50, 1.00},  -- blue

    hudBaseY = 20,
}

-- All state names in one table (spec requirement).
local S = {
    ROAM      = "roam",
    SCAN      = "scan",
    APPROACH  = "approach",
    SHOCKWAVE = "shockwave",
    DIAGNOSE  = "diagnose",
    REPORT    = "report",
    REVERSE   = "reverse",
    DISABLED  = "disabled",
}

---------------------------------------------------------------------------
-- INSTANCE STATE (per script state; several scouts = several instances)
---------------------------------------------------------------------------
local state = {
    veh = 0, body = 0,
    yawJoint = 0, pitchJoint = 0,
    statusLight = 0, headLight = 0,
    owner = "", hudIndex = 1,
    st = S.ROAM, returnState = S.ROAM,
    wasManual = false,

    wp = nil, path = {}, pathIndex = 1,
    pathDest = nil, pathDirty = false, lastPathQuery = -99, pathFail = 0,

    target = nil, targetId = nil,
    retries = 0, lowSpeedT = 0, reverseUntil = 0, lastSteer = 0,
    flipT = 0,
    shockStart = 0, reportUntil = 0,
    diag = nil,
    cooldownUntil = {},           -- [vehicleId] = time
    avoid = {},                   -- cached ray fan distances
    sound = 0,
}

local TIMER_KEYS = { "scanT", "pathT", "wpT", "rayT", "turretT", "sampleT", "renewT" }

---------------------------------------------------------------------------
-- SMALL HELPERS
---------------------------------------------------------------------------
local function clamp(v, lo, hi)
    if v < lo then return lo elseif v > hi then return hi end
    return v
end

local function selfT()   return GetBodyTransform(state.body) end
local function selfPos() return selfT().pos end

local function selfForward()
    local f = TransformToParentVec(selfT(), Vec(0, 0, 1))
    f = Vec(f[1] * CFG.forwardSign, 0, f[3] * CFG.forwardSign)
    if VecLength(f) < 1e-5 then return Vec(0, 0, 1) end
    return VecNormalize(f)
end

local function selfSpeed() return VecLength(GetBodyVelocity(state.body)) end
local function selfUpY()
    return TransformToParentVec(selfT(), Vec(0, 1, 0))[2]
end

local function vehPos(v) return GetVehicleTransform(v).pos end

local function distXZ(a, b)
    local dx, dz = a[1] - b[1], a[3] - b[3]
    return math.sqrt(dx * dx + dz * dz)
end

-- Signed XZ angle from -> to, degrees. Positive = "to" is toward +X side
-- of "from" (with +Z forward / +X right). steerSign/yawSign absorb the
-- engine's motor-direction conventions.
local function signedAngleXZ(from, to)
    local dot    = from[1] * to[1] + from[3] * to[3]
    local crossY = from[3] * to[1] - from[1] * to[3]
    return math.deg(atan2(crossY, dot))
end

local function rotateXZ(v, deg)
    local r = math.rad(deg)
    local c, s = math.cos(r), math.sin(r)
    return Vec(v[1] * c + v[3] * s, 0, -v[1] * s + v[3] * c)
end

local function setStatusLight(c, intensity)
    if state.statusLight ~= 0 then
        SetLightColor(state.statusLight, c[1], c[2], c[3])
        SetLightIntensity(state.statusLight, intensity or 1.5)
        SetLightEnabled(state.statusLight, true)
    end
end

local function park(dt)
    DriveVehicle(state.veh, 0, 0, 1, dt)   -- handbrake hold
end

local function targetValid()
    return state.target and state.target ~= 0 and IsHandleValid(state.target)
end

---------------------------------------------------------------------------
-- PATH MANAGEMENT (QueryPath strictly throttled)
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
        due = state.pathT:ready()
    end
    if not due then return end

    state.lastPathQuery = t
    state.pathT:reset()
    state.pathDirty = false

    -- QueryPath(from, to, maxDist, targetRadius) -> array of Vec3 points.
    -- Empty/short result = unreachable.
    local p = QueryPath(selfPos(), dest, CFG.pathMaxDist, CFG.pathTargetRadius)
    if p and #p >= 2 then
        state.path, state.pathIndex, state.pathFail = p, 1, 0
    else
        state.path = {}
        state.pathFail = state.pathFail + 1
    end
end

---------------------------------------------------------------------------
-- OBSTACLE FAN (throttled; origins pushed OUTSIDE the chassis because
-- QueryRaycast has no exclude-body parameter)
---------------------------------------------------------------------------
local function updateAvoidance()
    local p   = selfPos()
    local fwd = selfForward()
    local right = VecNormalize(VecCross(Vec(0, 1, 0), fwd))  -- up x fwd = right

    local function rayFrom(origin, dir, maxDist)
        local hit, dist = QueryRaycast(origin, dir, maxDist)
        if hit then return dist end
        return nil
    end

    local nose = VecAdd(p, VecScale(fwd, 1.15)); nose[2] = p[2] + 0.35
    state.avoid.f  = rayFrom(nose, fwd, CFG.avoidDist)
    state.avoid.fl = rayFrom(nose, rotateXZ(fwd,  30), CFG.avoidDist)
    state.avoid.fr = rayFrom(nose, rotateXZ(fwd, -30), CFG.avoidDist)

    local oR = VecAdd(p, VecScale(right,  0.65)); oR[2] = p[2] + 0.35
    local oL = VecAdd(p, VecScale(right, -0.65)); oL[2] = p[2] + 0.35
    state.avoid.r = rayFrom(oR, right, CFG.sideDist)
    state.avoid.l = rayFrom(oL, VecScale(right, -1), CFG.sideDist)
end

---------------------------------------------------------------------------
-- DRIVING CORE
---------------------------------------------------------------------------
local function enterReverse(t)
    state.returnState  = state.st
    state.st           = S.REVERSE
    state.reverseUntil = t + CFG.reverseTime
    state.retries      = state.retries + 1
    state.lowSpeedT    = 0
end

-- Drive toward a world point. Returns horizontal distance remaining.
local function driveTowards(point, driveBase, maxSpeed, dt, t)
    local pos = selfPos()
    local fwd = selfForward()
    local to  = VecSub(point, pos); to[2] = 0
    local d   = VecLength(to)
    local dir = d > 0.01 and VecScale(to, 1 / d) or fwd
    local ang = signedAngleXZ(fwd, dir)
    local a   = math.abs(ang)

    local steer = clamp(ang / CFG.steerFullDeg, -1, 1) * CFG.steerSign
    local drive = driveBase * math.max(0.25, 1 - a / 120)
    if a > 100 then
        drive, steer = -0.35, -steer       -- target behind: back around
    end

    -- Arrival slowdown / park
    if d < 3.0 then drive = drive * (d / 3.0) end
    if d < 0.8 then park(dt); state.lastSteer = steer; return d end

    -- Speed cap
    if selfSpeed() > maxSpeed then drive = 0 end

    -- Cached obstacle fan
    local av = state.avoid
    if av.f and av.f < CFG.stopDist then
        enterReverse(t)
        return d
    elseif av.f and av.f < CFG.slowDist then
        drive = drive * 0.3
    end
    if av.l and av.l < 1.2 then steer = steer - 0.5 * CFG.steerSign end
    if av.r and av.r < 1.2 then steer = steer + 0.5 * CFG.steerSign end
    steer = clamp(steer, -1, 1)

    state.lastSteer = steer
    DriveVehicle(state.veh, drive, steer, 0, dt)

    -- Stuck detection: commanding throttle but barely moving
    if drive > 0.3 and selfSpeed() < CFG.stuckSpeed then
        state.lowSpeedT = state.lowSpeedT + dt
    else
        state.lowSpeedT = 0
    end
    if state.lowSpeedT > CFG.stuckTime then enterReverse(t) end
    return d
end

-- Follow the cached path. Returns true when the last point is consumed.
local function followPath(dt, driveBase, maxSpeed, t)
    if #state.path == 0 then
        if state.pathDest then
            driveTowards(state.pathDest, driveBase, maxSpeed, dt, t)
        end
        return false
    end
    local p = selfPos()
    while state.pathIndex <= #state.path
          and distXZ(p, state.path[state.pathIndex]) < CFG.pointReachDist do
        state.pathIndex = state.pathIndex + 1
    end
    if state.pathIndex > #state.path then return true end
    driveTowards(state.path[state.pathIndex], driveBase, maxSpeed, dt, t)
    return false
end

---------------------------------------------------------------------------
-- TURRET (yaw sweep while roaming; lock-on while scanning/diagnosing)
---------------------------------------------------------------------------
local function updateTurret(t)
    if state.yawJoint == 0 or state.pitchJoint == 0 then return end
    local yaw, pitch = 0, -5

    if (state.st == S.DIAGNOSE or state.st == S.SHOCKWAVE) and targetValid() then
        local tp  = vehPos(state.target)
        local sp  = selfPos()
        local dir = VecSub(tp, sp); dir[2] = 0
        if VecLength(dir) > 0.01 then
            yaw = signedAngleXZ(selfForward(), VecNormalize(dir))
            local dy = tp[2] + 0.5 - sp[2]
            pitch = clamp(-math.deg(atan2(dy, VecLength(dir))),
                          CFG.turretPitchMin, CFG.turretPitchMax)
        end
    elseif not state.wasManual then
        -- Triangle-wave sweep between -sweep and +sweep degrees.
        local A = CFG.turretSweepDeg
        local cycle = (t * CFG.turretSweepSpeed) % (4 * A)
        yaw = (cycle < 2 * A) and (cycle - A) or (3 * A - cycle)
    end

    -- SetJointMotorTarget(joint, target, maxVel, strength)
    -- Hinge target assumed to be in DEGREES (flagged in the API list).
    SetJointMotorTarget(state.yawJoint,   yaw * CFG.yawSign,
                        CFG.turretMotorVel, CFG.turretMotorForce)
    SetJointMotorTarget(state.pitchJoint, pitch,
                        CFG.turretMotorVel, CFG.turretMotorForce)
end

---------------------------------------------------------------------------
-- TARGET SELECTION (runs at most once per scanInterval, staggered)
---------------------------------------------------------------------------
local function considerTargets(t)
    local p = selfPos()
    local best, bestScore = nil, CFG.minScore

    -- Drone quick-scan reports get a priority bonus.
    local droneBonus = {}
    for _, r in ipairs(Report.GetOpenReports()) do
        droneBonus[r.targetVehicleId] = true
    end

    -- Real signature: FindVehicles(tag, global). "" = all, true = level-wide.
    -- Radius filtering is done manually (no positional FindVehicles exists).
    local list = FindVehicles("", true)
    for _, v in ipairs(list) do
        if v ~= state.veh and not HasTag(v, "autobot") then
            local id = tostring(v)
            local vp = vehPos(v)
            local d  = distXZ(p, vp)
            if d <= CFG.scanRadius then
                local h = Autobots.GetVehicleHealth(v)
                if h < Autobots.DAMAGE_THRESHOLD_LOW then
                    -- 60 s cooldown unless condition got worse
                    local cooled = (state.cooldownUntil[id] or 0) < t
                    local lastK  = Report.LAST_PREFIX .. id
                    local recent = HasKey(lastK)
                                   and (t - GetFloat(lastK) < CFG.cooldown)
                    local worse  = (GetFloat(Report.LAST_HEALTH_PREFIX .. id) - h) > 0.02
                    if cooled and (not recent or worse) then
                        local heldBy = Autobots.Claim.Owner(id, t)
                        if not heldBy or heldBy == state.owner then
                            local score = (1 - h) * 2
                                        + (droneBonus[id] and 0.5 or 0)
                                        - d / CFG.scanRadius
                            if score > bestScore then
                                best, bestScore = v, score
                            end
                        end
                    end
                end
            end
        end
    end
    return best
end

---------------------------------------------------------------------------
-- STATE TRANSITIONS
---------------------------------------------------------------------------
local function pickWaypoint()
    local p   = selfPos()
    local ang = math.random() * 2 * math.pi
    local d   = CFG.wpMinDist + math.random() * (CFG.wpMaxDist - CFG.wpMinDist)
    state.wp  = Vec(p[1] + math.cos(ang) * d, p[2], p[3] + math.sin(ang) * d)
    state.retries = 0
    requestPath(state.wp)
end

local function abortTarget(reason, t)
    if state.targetId then
        Autobots.Claim.Release(state.targetId, state.owner)
        state.cooldownUntil[state.targetId] = t + CFG.abortBackoff
    end
    Autobots.Debug.print("scout abort: " .. tostring(reason))
    state.target, state.targetId = nil, nil
    state.path, state.wp = {}, nil
    state.st = S.ROAM
    setStatusLight(CFG.ledRoam)
end

local function beginApproach(v, t)
    state.target   = v
    state.targetId = tostring(v)
    state.st       = S.APPROACH
    state.retries  = 0
    state.pathFail = 0
    state.renewT:reset()
    setStatusLight(CFG.ledBusy)
    requestPath(state.wp) -- replaced below; keeps path machinery warm
    Autobots.Toast.show(
        string.format("SCOUT: investigating vehicle #%s (%.0f%%)",
                      state.targetId, Autobots.GetVehicleHealth(v) * 100),
        3.0, CFG.ledBusy)
end

local function standoffPoint()
    local tp  = vehPos(state.target)
    local dir = VecSub(selfPos(), tp); dir[2] = 0
    local l   = VecLength(dir)
    dir = l > 0.01 and VecScale(dir, 1 / l) or Vec(1, 0, 0)
    return VecAdd(tp, VecScale(dir, CFG.standoff)), tp
end

-- Visual-only "AI health checker" burst.
local function scanBurst(pos)
    ParticleReset()
    ParticleType("plain")
    ParticleTile(5)                                  -- soft glow tile
    ParticleColor(0.3, 0.9, 1.0, 0.05, 0.2, 0.8)
    ParticleRadius(0.12, 0.02, "easeout")
    ParticleEmissive(4, 0, "easeout")
    ParticleGravity(-0.5, 0)
    ParticleDrag(0.5, 0.2)
    ParticleCollide(0, 0)
    for i = 1, 36 do
        local a = (i / 36) * 2 * math.pi
        SpawnParticle(Vec(pos[1], pos[2] + 0.4, pos[3]),
                      Vec(math.cos(a) * 4, 0.6, math.sin(a) * 4), 0.9)
    end
end

local function beginShockwave(t)
    state.st = S.SHOCKWAVE
    state.shockStart = t
    local tp = vehPos(state.target)
    state.diag = {
        start = t, healthStart = Autobots.GetVehicleHealth(state.target),
        healthEnd = nil, lastPos = tp, startPos = tp,
        count = 0, still = 0, flipped = 0, wedged = 0, air = 0, throttleNoMove = 0,
    }
    scanBurst(tp)
    if state.sound ~= 0 then
        PlaySound(state.sound, tp, 0.8)
    end
end

local function beginDiagnose(t)
    state.st = S.DIAGNOSE
    state.diag.start = t
    state.sampleT:reset()
    setStatusLight(CFG.ledBusy)
end

local function renewClaimOrAbort(t)
    if state.renewT:ready() then
        if not Autobots.Claim.Renew(state.targetId, state.owner, t, CFG.claimTTL) then
            abortTarget("claim-lost", t)
            return false
        end
    end
    return true
end

---------------------------------------------------------------------------
-- DIAGNOSIS SAMPLING (every 0.5 s during the 10 s window)
---------------------------------------------------------------------------
local function sampleTarget()
    local v, d = state.target, state.diag
    d.count = d.count + 1

    local h = Autobots.GetVehicleHealth(v)
    d.healthEnd = h

    local body  = GetVehicleBody(v)
    local speed = VecLength(GetBodyVelocity(body))
    if speed < CFG.targetStillSpeed then d.still = d.still + 1 end

    local upY = TransformToParentVec(GetBodyTransform(body), Vec(0, 1, 0))[2]
    if upY < CFG.targetFlipUpDot then d.flipped = d.flipped + 1 end

    local tp = vehPos(v)
    d.lastPos = tp
    local origin = Vec(tp[1], tp[2] + 0.5, tp[3])

    -- Wedged: 4 outward rays; hits closer than 1.2 m are likely the
    -- target's own body and are ignored (raycast has no body-exclude arg).
    local walls = 0
    local dirs = { Vec(1,0,0), Vec(-1,0,0), Vec(0,0,1), Vec(0,0,-1) }
    for _, dir in ipairs(dirs) do
        local hit, dist = QueryRaycast(origin, dir, 2.6)
        if hit and dist > 1.2 then walls = walls + 1 end
    end
    if walls >= 3 and speed < CFG.targetStillSpeed then
        d.wedged = d.wedged + 1
    end

    -- High-centered / wheels off ground: ground unusually far below.
    local hitG, gDist = QueryRaycast(origin, Vec(0, -1, 0), 3.0)
    if hitG and gDist > 1.3 and speed < CFG.targetStillSpeed then
        d.air = d.air + 1
    end

    -- Player throttling but not moving (rare: player entry usually aborts).
    if GetPlayerVehicle() == v and speed < 0.1
       and (InputDown("forward") or InputDown("back")) then
        d.throttleNoMove = d.throttleNoMove + 1
    end
end

local function finishDiagnosis(lost, t)
    local d = state.diag
    local samples = {
        valid       = not lost,
        healthStart = d.healthStart,
        healthEnd   = lost and 0 or (d.healthEnd or d.healthStart),
        count       = d.count,
        stillCount  = d.still,
        flippedCount = d.flipped,
        wedgedCount = d.wedged,
        airCount    = d.air,
        playerThrottleNoMoveCount = d.throttleNoMove,
    }
    local status, reasons = Autobots.ClassifyDiagnosis(samples)
    if not status then
        abortTarget("recovered", t)
        return
    end

    -- REPORT state: blue light while "sending".
    state.st = S.REPORT
    state.reportUntil = t + CFG.reportTime
    setStatusLight(CFG.ledReport, 2.5)

    local pos = d.lastPos or d.startPos
    Report.PostScoutReport(state.targetId, samples.healthEnd,
                           { x = pos[1], y = pos[2], z = pos[3] },
                           status, reasons, t)
    state.cooldownUntil[state.targetId] = t + CFG.cooldown

    Autobots.Toast.show(
        string.format("SCOUT REPORT: Vehicle #%s | %s | Condition %.0f%%",
                      state.targetId, string.upper(status), samples.healthEnd * 100),
        4.0, CFG.ledReport)
end

---------------------------------------------------------------------------
-- STATE HANDLERS
---------------------------------------------------------------------------
local function roamTick(dt, t)
    if not state.wp
       or distXZ(selfPos(), state.wp) < CFG.wpReachDist
       or state.wpT:ready()
       or state.pathFail >= CFG.maxRetries then
        pickWaypoint()
    end
    updatePath(state.wp, t)
    followPath(dt, CFG.roamDrive, CFG.maxSpeedRoam, t)
    if state.scanT:ready() then state.st = S.SCAN end
end

local function scanTick(dt, t)
    park(dt)
    -- Prune expired cooldowns (cheap, once per scan).
    for id, until in pairs(state.cooldownUntil) do
        if until < t then state.cooldownUntil[id] = nil end
    end
    local v = considerTargets(t)
    if v and Autobots.Claim.Try(tostring(v), state.owner, t, CFG.claimTTL) then
        beginApproach(v, t)
    else
        state.st = S.ROAM
    end
end

local function approachTick(dt, t)
    if not targetValid() then abortTarget("target-lost", t); return end
    if GetPlayerVehicle() == state.target then
        abortTarget("player-entered", t); return
    end
    if not renewClaimOrAbort(t) then return end

    local sp, tp = standoffPoint()
    if distXZ(selfPos(), tp) > CFG.scanRadius * 1.5 then
        abortTarget("target-out-of-range", t); return
    end
    updatePath(sp, t)
    followPath(dt, CFG.approachDrive, CFG.maxSpeedApproach, t)

    if distXZ(selfPos(), tp) <= CFG.arriveDist
       and selfSpeed() < CFG.arriveMaxSpeed then
        beginShockwave(t)
    end
end

local function shockwaveTick(dt, t)
    park(dt)
    if not targetValid() then finishDiagnosis(true, t); return end
    local tp = vehPos(state.target)
    local k  = clamp((t - state.shockStart) / CFG.shockwaveTime, 0, 1)

    -- Expanding ring + rising inner ring (dome hint). DebugLine is the real
    -- world-line API (there is no DrawLine); raw call so the effect shows
    -- even with the debug overlay off. If lines don't render from tick(),
    -- move this block into draw(dt).
    local r  = k * CFG.shockwaveRadius
    local n  = CFG.ringSegments
    for i = 0, n - 1 do
        local a0 = (i / n) * 2 * math.pi
        local a1 = ((i + 1) / n) * 2 * math.pi
        DebugLine(Vec(tp[1] + math.cos(a0) * r, tp[2] + 0.15, tp[3] + math.sin(a0) * r),
                  Vec(tp[1] + math.cos(a1) * r, tp[2] + 0.15, tp[3] + math.sin(a1) * r),
                  0.3, 0.9, 1.0)
        local r2 = r * 0.6
        DebugLine(Vec(tp[1] + math.cos(a0) * r2, tp[2] + 0.15 + k * 1.5, tp[3] + math.sin(a0) * r2),
                  Vec(tp[1] + math.cos(a1) * r2, tp[2] + 0.15 + k * 1.5, tp[3] + math.sin(a1) * r2),
                  0.3, 0.9, 1.0)
    end
    PointLight(Vec(tp[1], tp[2] + 1.0, tp[3]), 0.3, 0.9, 1.0, 3.0 * (1 - k))

    if k >= 1 then beginDiagnose(t) end
end

local function diagnoseTick(dt, t)
    park(dt)
    if not targetValid() then finishDiagnosis(true, t); return end
    if GetPlayerVehicle() == state.target then
        abortTarget("player-entered", t); return
    end
    if not renewClaimOrAbort(t) then return end

    local tp = vehPos(state.target)
    if distXZ(tp, state.diag.startPos) > CFG.targetMoveAbort then
        abortTarget("target-moved", t); return
    end

    -- Ambient yellow "checker" pulse on the target.
    PointLight(Vec(tp[1], tp[2] + 1.0, tp[3]), 1.0, 0.85, 0.2,
               0.6 + 0.4 * math.sin(t * 6))

    if state.sampleT:ready() then sampleTarget() end
    if t - state.diag.start >= CFG.diagnoseTime then
        finishDiagnosis(false, t)
    end
end

local function reportTick(dt, t)
    park(dt)
    if t >= state.reportUntil then
        Autobots.Claim.Release(state.targetId, state.owner)
        state.target, state.targetId = nil, nil
        state.path, state.wp = {}, nil
        state.st = S.ROAM
        setStatusLight(CFG.ledRoam)
    end
end

local function reverseTick(dt, t)
    DriveVehicle(state.veh, CFG.reverseDrive, -state.lastSteer, 0, dt)
    if t >= state.reverseUntil then
        if state.retries > CFG.maxRetries then
            if state.returnState == S.APPROACH then
                abortTarget("unreachable", t)
            else
                state.wp, state.path = nil, {}
                state.retries = 0
                state.st = S.ROAM
            end
        else
            state.pathDirty = true      -- force a (still throttled) repath
            state.st = state.returnState
        end
    end
end

---------------------------------------------------------------------------
-- INIT
---------------------------------------------------------------------------
function init()
    -- Local scope = this prefab instance, so these find OUR parts even
    -- with several scouts spawned.
    state.body = FindBody("chassis")
    if state.body and state.body ~= 0 then
        state.veh = GetBodyVehicle(state.body)
    end
    if not state.veh or state.veh == 0 then
        state.veh = FindVehicle("scout")   -- local-scope fallback
        if state.veh ~= 0 then state.body = GetVehicleBody(state.veh) end
    end
    if not state.veh or state.veh == 0 then
        Autobots.Toast.show("SCOUT: init failed (no vehicle handle)", 5, CFG.ledError)
        return
    end

    state.yawJoint    = FindJoint("turret_yaw")
    state.pitchJoint  = FindJoint("turret_pitch")
    state.statusLight = FindLight("status")
    state.headLight   = FindLight("headlight")
    if state.headLight ~= 0 then SetLightEnabled(state.headLight, true) end

    -- Unique instance id (HUD offset + claim ownership).
    local n = GetInt("level.autobots.scoutCount") + 1
    SetInt("level.autobots.scoutCount", n)
    state.hudIndex = n
    math.randomseed(math.floor(GetTime() * 1000) + n * 7919)
    state.owner = string.format("scout%d_%d_%d",
                                n, math.floor(GetTime() * 1000), math.random(1000, 9999))

    -- Timers, with random phase so multiple scouts stagger their scans.
    state.scanT   = Autobots.MakeTimer(CFG.scanInterval)
    state.pathT   = Autobots.MakeTimer(CFG.pathInterval)
    state.wpT     = Autobots.MakeTimer(CFG.wpInterval)
    state.rayT    = Autobots.MakeTimer(CFG.rayInterval)
    state.turretT = Autobots.MakeTimer(CFG.turretInterval)
    state.sampleT = Autobots.MakeTimer(CFG.sampleInterval)
    state.renewT  = Autobots.MakeTimer(CFG.claimRenew)
    state.scanT.last = -math.random() * CFG.scanInterval
    state.wpT.last   = -math.random() * CFG.wpInterval

    if CFG.scanSound ~= "" then
        state.sound = LoadSound(CFG.scanSound) or 0
    end

    setStatusLight(CFG.ledRoam)
    Autobots.Toast.show("SCOUT online (AI driving). Enter vehicle for manual control.",
                        4.0, CFG.ledRoam)
end

---------------------------------------------------------------------------
-- TICK (physics + AI)
---------------------------------------------------------------------------
function tick(dt)
    if not state.veh or state.veh == 0 or not IsHandleValid(state.veh) then return end
    local t = GetTime()
    for _, k in ipairs(TIMER_KEYS) do state[k]:update(t) end

    -- Debug toggle. TODO: verify raw-key input identifiers ("f7"); the
    -- registry key below is a guaranteed fallback.
    if InputPressed("f7") then Autobots.Debug.toggle() end
    if HasKey("level.autobots.debug") then
        Autobots.Debug.enabled = GetBool("level.autobots.debug")
    end

    -- MANUAL MODE: player in the seat -> AI fully yields. The game's own
    -- vehicle handling drives player-occupied vehicles, so we deliberately
    -- do NOT call DriveVehicle here (avoids double-driving).
    local manual = (GetPlayerVehicle() == state.veh)
    if manual then
        if not state.wasManual then
            if state.targetId then
                Autobots.Claim.Release(state.targetId, state.owner)
            end
            state.target, state.targetId = nil, nil
            state.path, state.wp = {}, nil
            state.st = S.ROAM
            Autobots.Toast.show("SCOUT: manual control. Exit vehicle to resume AI.",
                                3.0, CFG.ledBusy)
        end
        state.wasManual = true
        if state.turretT:ready() then updateTurret(t) end
        return
    elseif state.wasManual then
        state.wasManual = false
        state.st = S.ROAM
        setStatusLight(CFG.ledRoam)
        Autobots.Toast.show("SCOUT: AI control resumed.", 2.5, CFG.ledRoam)
    end

    -- SAFETY: flipped > 5 s or destroyed -> red, AI halted.
    if selfUpY() < CFG.flipUpDot then
        state.flipT = state.flipT + dt
    else
        state.flipT = 0
    end
    if state.st ~= S.DISABLED and
       (state.flipT > CFG.flipTime or Autobots.GetVehicleHealth(state.veh) <= 0.05) then
        if state.targetId then Autobots.Claim.Release(state.targetId, state.owner) end
        state.st = S.DISABLED
        setStatusLight(CFG.ledError, 2.5)
        Autobots.Toast.show("SCOUT: fault (flipped/destroyed) - AI halted.",
                            4.0, CFG.ledError)
    end
    if state.st == S.DISABLED then park(dt); return end

    -- Throttled obstacle fan, then the state machine.
    if state.rayT:ready() then updateAvoidance() end

    if     state.st == S.ROAM      then roamTick(dt, t)
    elseif state.st == S.SCAN      then scanTick(dt, t)
    elseif state.st == S.APPROACH  then approachTick(dt, t)
    elseif state.st == S.SHOCKWAVE then shockwaveTick(dt, t)
    elseif state.st == S.DIAGNOSE  then diagnoseTick(dt, t)
    elseif state.st == S.REPORT    then reportTick(dt, t)
    elseif state.st == S.REVERSE   then reverseTick(dt, t)
    end

    if state.turretT:ready() then updateTurret(t) end

    -- Debug world overlay (throttled drawing is fine at frame rate).
    if Autobots.Debug.enabled then
        if state.wp then
            Autobots.Debug.cross({x=state.wp[1], y=state.wp[2], z=state.wp[3]},
                                 0.5, {1, 1, 0})
        end
        for i = state.pathIndex, #state.path - 1 do
            local a, b = state.path[i], state.path[i + 1]
            Autobots.Debug.line({x=a[1],y=a[2],z=a[3]}, {x=b[1],y=b[2],z=b[3]},
                                {0, 1, 1})
        end
        if targetValid() then
            local tp = vehPos(state.target)
            Autobots.Debug.cross({x=tp[1], y=tp[2]+1, z=tp[3]}, 0.6, {1, 0.2, 0.2})
        end
    end
end

---------------------------------------------------------------------------
-- DRAW (UI only)
---------------------------------------------------------------------------
function draw(dt)
    Autobots.Toast.draw(dt)
    if not state.veh or state.veh == 0 then return end

    UiPush()
        UiTranslate(20, CFG.hudBaseY + (state.hudIndex - 1) * 64)
        UiAlign("left top")
        UiFont("bold.ttf", 16)
        UiColor(1, 1, 1, 0.85)
        UiText(string.format("SCOUT %d: %s%s", state.hudIndex, state.st,
                             state.wasManual and " (manual)" or ""))
        UiFont("regular.ttf", 13)

        if state.st == S.DIAGNOSE and state.diag then
            local pr = clamp((GetTime() - state.diag.start) / CFG.diagnoseTime, 0, 1)
            UiTranslate(0, 20)
            UiColor(1, 0.85, 0.2, 0.9)
            UiText(string.format("DIAGNOSING #%s  %d%%",
                                 state.targetId or "?", math.floor(pr * 100)))
            UiTranslate(0, 18)
            UiColor(0.15, 0.15, 0.15, 0.7)
            UiRect(180, 8)
            UiColor(1, 0.85, 0.2, 0.95)
            UiRect(180 * pr, 8)
        elseif state.st == S.SHOCKWAVE then
            UiTranslate(0, 20)
            UiColor(0.3, 0.9, 1, 0.9)
            UiText("SCANNING TARGET...")
        elseif state.st == S.APPROACH then
            UiTranslate(0, 20)
            UiColor(1, 0.85, 0.2, 0.8)
            UiText(string.format("RESPONDING TO #%s", state.targetId or "?"))
        end
    UiPop()

    if Autobots.Debug.enabled then
        Autobots.Debug.print(string.format(
            "scout%d st=%s tgt=%s wp=%s path=%d/%d spd=%.1f retries=%d diag=%.1f",
            state.hudIndex, state.st, tostring(state.targetId),
            state.wp and string.format("(%.1f,%.1f)", state.wp[1], state.wp[3]) or "none",
            state.pathIndex, #state.path, selfSpeed(), state.retries,
            (state.diag and state.st == S.DIAGNOSE)
                and (GetTime() - state.diag.start) or 0))
    end
end