#include "../lib/common.lua"
--[[
    AutoBots - Scout Drone behavior (bots/drone.lua)
    
    Attached to prefabs/drone.xml via its <Script> tag (not shown; add
    <Script file="../bots/drone.lua"/> inside the prefab if your build
    pipeline requires it, or rely on a global handler that finds drones
    by tag).
    
    Modes:
    - AI mode (default): roams, scans vehicles, reports damage.
    - Manual mode: player flies FPV with WASD + mouse.
    
    Communication with other AutoBots scripts is via the registry
    (see lib/common.lua Report system).
    ]]

    ---------------------------------------------------------------------------
    -- [CHANGED] Header comment only. Replace the old "shares the global Lua
    -- state" claim — it is false and dangerous:
    ---------------------------------------------------------------------------
    --[[
        AutoBots - shared helpers (common.lua)
    
        IMPORTANT: Teardown runs every <script> in its OWN Lua state.
        This file is a library: each bot script must pull it in with
            #include "../lib/common.lua"
        Cross-script communication happens ONLY through the registry.
        The double-include guard below is per-state, which is correct.
    ]]
    
    ---------------------------------------------------------------------------
    -- TUNABLE CONSTANTS
    ---------------------------------------------------------------------------
    local CFG = {
        -- Hover PID (vertical)
    hoverKp = 8.0,
    hoverKi = 0.4,
    hoverKd = 3.5,
    hoverMaxIntegral = 4.0,
    hoverTargetAlt  = 8.0,       -- meters above spawn
    hoverMaxImpulse = 40.0,

    -- Tilt stabilization (angular)
    tiltKp = 6.0,
    tiltKd = 2.5,
    tiltMaxAngular = 4.0,

    -- Damping
    linearDamping  = 0.8,
    angularDamping = 2.0,

    -- AI
    scanRadius     = 40.0,
    waypointRadius = 60.0,
    waypointMinAlt = 6.0,
    waypointMaxAlt = 14.0,
    scanInterval   = 1.0,        -- seconds between vehicle scans
    waypointInterval = 4.0,      -- seconds between waypoint picks
    observeTime    = 3.0,        -- seconds to hover over a damaged vehicle

    -- Obstacle avoidance
    avoidDistance  = 3.5,
    avoidUpBias    = 1.5,

    -- Manual
    manualAccel    = 12.0,
    manualMaxSpeed = 14.0,
    mouseSens      = 0.0025,

    -- Safety
    flipTimeout    = 5.0,

    -- LEDs
    ledPatrol  = {0.2, 1.0, 0.3},   -- green
    ledScan    = {1.0, 0.85, 0.2},  -- yellow/amber
    ledError   = {1.0, 0.15, 0.15}, -- red
}

---------------------------------------------------------------------------
-- STATE
---------------------------------------------------------------------------
local state = {
    -- Entity handles
    body       = nil,
    selfHandle = nil,     -- the vehicle handle
    ledShape   = nil,
    propShapes = {},      -- {fl, fr, rl, rr}

    -- Mode
    manual     = false,

    -- AI
    target     = nil,     -- {x,y,z} current waypoint
    observing  = nil,     -- vehicle handle being observed
    observeTimer = 0,

    -- Timers (recreated in OnInit)
    scanTimer  = nil,
    wpTimer    = nil,

    -- PID state
    hoverInt   = 0,
    hoverLastErr = 0,

    -- Safety
    flipStart  = nil,
    dead       = false,

    -- Prop spin visual (just a phase accumulator; we don't actually spin
    -- shapes per-frame in Teardown, but we can rotate them slowly).
    propPhase  = 0,

    -- Manual camera yaw/pitch
    yaw = 0, pitch = 0,

    -- Last game time we saw
    lastTime = 0,
}

---------------------------------------------------------------------------
-- HELPERS (local)
---------------------------------------------------------------------------
-- TODO: API-UNCERTAIN - Transform/Vec*/Quat* function names.
local function vLen(v)
    return math.sqrt(v[1]*v[1] + v[2]*v[2] + v[3]*v[3])
end
local function vSub(a, b)
    return { a[1]-b[1], a[2]-b[2], a[3]-b[3] }
end
local function vAdd(a, b)
    return { a[1]+b[1], a[2]+b[2], a[3]+b[3] }
end
local function vScale(a, s)
    return { a[1]*s, a[2]*s, a[3]*s }
end
local function vNorm(a)
    local l = vLen(a)
    if l < 1e-6 then return {0,0,0} end
    return { a[1]/l, a[2]/l, a[3]/l }
end
local function vDot(a, b)
    return a[1]*b[1] + a[2]*b[2] + a[3]*b[3]
end

local function bodyPos()
    if not state.body then return {0,0,0} end
    -- TODO: API-UNCERTAIN - GetBodyTransform returns a Transform table
    -- with .pos = {x,y,z} and .rot = quaternion.
    local t = GetBodyTransform(state.body)
    return t and t.pos or {0,0,0}
end

local function bodyUp()
    if not state.body then return {0,1,0} end
    local t = GetBodyTransform(state.body)
    if not t then return {0,1,0} end
    -- Rotate the local +Y axis by the body's quaternion.
    -- TODO: API-UNCERTAIN - QuatRotateVec signature.
    if QuatRotateVec then
        local u = QuatRotateVec(t.rot, 0, 1, 0)
        return { u[1] or u.x, u[2] or u.y, u[3] or u.z }
    end
    return {0,1,0}
end

local function bodyForward()
    if not state.body then return {1,0,0} end
    local t = GetBodyTransform(state.body)
    if not t then return {1,0,0} end
    if QuatRotateVec then
        local f = QuatRotateVec(t.rot, 1, 0, 0)
        return { f[1] or f.x, f[2] or f.y, f[3] or f.z }
    end
    return {1,0,0}
end

local function bodyVelocity()
    if not state.body then return {0,0,0} end
    -- TODO: API-UNCERTAIN - GetBodyVelocity returns {x,y,z} or x,y,z.
    local v = GetBodyVelocity(state.body)
    if type(v) == "table" then return v end
    return {0,0,0}
end

local function bodyAngularVelocity()
    if not state.body then return {0,0,0} end
    -- TODO: API-UNCERTAIN - GetBodyAngularVelocity.
    local v = GetBodyAngularVelocity(state.body)
    if type(v) == "table" then return v end
    return {0,0,0}
end

local function setLedColor(color)
    if not state.ledShape then return end
    -- TODO: API-UNCERTAIN - SetShapeColor / SetShapeMaterial / SetShapeEmissive.
    if SetShapeColor then
        SetShapeColor(state.ledShape, color[1], color[2], color[3])
    end
end

local function findChildShapesByTag(tagPrefix)
    local out = {}
    -- TODO: API-UNCERTAIN - FindShapes(scope, tag) signature.
    -- Common Teardown pattern: FindShapes returns shape handles for a scope.
    if not FindShapes then return out end
    local shapes = { FindShapes(state.selfHandle) }
    for _, s in ipairs(shapes) do
        -- TODO: API-UNCERTAIN - GetTagValue.
        if GetTagValue then
            local tag = GetTagValue(s, "tag")
            if tag and tag:find(tagPrefix, 1, true) == 1 then
                table.insert(out, s)
            end
        end
    end
    return out
end

---------------------------------------------------------------------------
-- INIT
---------------------------------------------------------------------------
function init()
    -- The script is attached to the drone prefab. The "vehicle" handle
    -- is the prefab's root. We find our own body + tagged child shapes.
    -- TODO: API-UNCERTAIN - how a prefab-attached script gets its own handle.
    -- Common pattern: the first argument to the script is the parent handle,
    -- accessible via a global like 'this' or via GetParentShape. We use a
    -- conservative approach: look for any vehicle whose main body has a
    -- shape tagged "led.status".
    state.selfHandle = nil
    state.body       = nil
    state.ledShape   = nil
    state.propShapes = {}

    -- Try to find ourselves by scanning vehicles for the LED tag.
    if FindVehicles then
        -- TODO: API-UNCERTAIN - FindVehicles() with no args returns all?
        local all = { FindVehicles() }
        for _, v in ipairs(all) do
            local shapes = { FindShapes(v) }
            for _, s in ipairs(shapes) do
                if GetTagValue and GetTagValue(s, "tag") == "led.status" then
                    state.selfHandle = v
                    state.ledShape   = s
                    state.body       = GetVehicleBody and GetVehicleBody(v)
                    break
                end
            end
            if state.selfHandle then break end
        end
    end

    if state.selfHandle then
        local allShapes = { FindShapes(state.selfHandle) }
        for _, s in ipairs(allShapes) do
            local tag = GetTagValue and GetTagValue(s, "tag") or ""
            if tag == "prop.fl" then state.propShapes[1] = s
            elseif tag == "prop.fr" then state.propShapes[2] = s
            elseif tag == "prop.rl" then state.propShapes[3] = s
            elseif tag == "prop.rr" then state.propShapes[4] = s
            end
        end
    end

    state.scanTimer = Autobots.MakeTimer(CFG.scanInterval)
    state.wpTimer   = Autobots.MakeTimer(CFG.waypointInterval)

    setLedColor(CFG.ledPatrol)
    Autobots.Toast.show("AutoBots drone online.", 3.0, CFG.ledPatrol)
end

---------------------------------------------------------------------------
-- AI: WAYPOINT / AVOIDANCE / SCAN
---------------------------------------------------------------------------
local function pickNewWaypoint()
    local p = bodyPos()
    -- Random direction in horizontal plane, random altitude.
    local ang = math.random() * math.pi * 2
    local dist = 10 + math.random() * (CFG.waypointRadius - 10)
    local alt  = CFG.waypointMinAlt +
                 math.random() * (CFG.waypointMaxAlt - CFG.waypointMinAlt)
    state.target = {
        p[1] + math.cos(ang) * dist,
        alt,
        p[3] + math.sin(ang) * dist,
    }
end

local function rayHit(pos, dir, maxDist)
    -- TODO: API-UNCERTAIN - QueryRaycast signature:
    --   QueryRaycast(posX,posY,posZ, dirX,dirY,dirZ, maxDist, [excludeBody])
    -- Returns distance or nil.
    if not QueryRaycast then return false end
    local d = QueryRaycast(
        pos[1], pos[2], pos[3],
        dir[1], dir[2], dir[3],
        maxDist,
        state.body
    )
    return (d ~= nil and d < maxDist), d
end

local function avoidanceSteer(pos, forward)
    -- Sample 5 rays: front, left, right, up, down.
    local up    = {0, 1, 0}
    local right = { forward[3], 0, -forward[1] } -- perpendicular in XZ
    local left  = { -right[1], 0, -right[3] }

    local steer = {0, 0, 0}
    local function addIfHit(dir, weight, lift)
        local hit = rayHit(pos, dir, CFG.avoidDistance)
        if hit then
            -- Push away from the obstacle direction, plus optional lift.
            steer[1] = steer[1] - dir[1] * weight
            steer[2] = steer[2] - dir[2] * weight + (lift or 0)
            steer[3] = steer[3] - dir[3] * weight
        end
    end

    addIfHit(forward, 1.2, 0)
    addIfHit(left,    0.8, 0)
    addIfHit(right,   0.8, 0)
    addIfHit(up,      0.6, 0)
    -- Down ray: if ground is very close, push up.
    local downDir = {0, -1, 0}
    local hitDown, dDown = rayHit(pos, downDir, 2.0)
    if hitDown and dDown and dDown < 1.5 then
        steer[2] = steer[2] + CFG.avoidUpBias
    end

    return steer
end

local function nearestDamagedVehicle()
    local p = bodyPos()
    -- TODO: API-UNCERTAIN - FindVehicles(pos, radius) signature and return.
    if not FindVehicles then return nil end
    local list = { FindVehicles(p[1], p[2], p[3], CFG.scanRadius) }
    local best, bestH = nil, 1.0
    for _, v in ipairs(list) do
        if v ~= state.selfHandle then
            local h = Autobots.GetVehicleHealth(v)
            local damaged = Autobots.IsDamaged(v, h < Autobots.DAMAGE_THRESHOLD_LOW)
            if damaged and h < bestH then
                bestH = h
                best  = v
            end
        end
    end
    return best, bestH
end

local function vehiclePosition(v)
    if not v then return nil end
    local body = GetVehicleBody and GetVehicleBody(v)
    if not body then return nil end
    local t = GetBodyTransform(body)
    return t and t.pos or nil
end

local function updateAI(now, dt)
    if state.dead then return end

    -- Periodic vehicle scan.
    state.scanTimer:update(now)
    if state.scanTimer:ready() then
        if state.observing == nil then
            local v, h = nearestDamagedVehicle()
            if v then
                state.observing = v
                state.observeTimer = 0
                setLedColor(CFG.ledScan)
                Autobots.Toast.show(
                    string.format("Drone: suspicious vehicle (h=%.0f%%)", h*100),
                    3.0, CFG.ledScan)
            end
        end
    end

    -- Observation flow: hover near the vehicle for observeTime seconds,
    -- then post a report and move on.
    if state.observing then
        local vp = vehiclePosition(state.observing)
        if vp then
            -- Hover 4m above the vehicle.
            state.target = { vp[1], vp[2] + 4, vp[3] }
        end
        state.observeTimer = state.observeTimer + dt
        if state.observeTimer >= CFG.observeTime then
            local vp2 = vehiclePosition(state.observing) or bodyPos()
            local h   = Autobots.GetVehicleHealth(state.observing)
            Autobots.Report.PostReport(
                state.observing, h,
                { x = vp2[1], y = vp2[2], z = vp2[3] },
                "drone", now)
            Autobots.Toast.show("Drone: damage report filed.", 3.0, CFG.ledPatrol)
            state.observing = nil
            state.observeTimer = 0
            setLedColor(CFG.ledPatrol)
        end
    end

    -- Waypoint selection (only when not observing).
    state.wpTimer:update(now)
    if state.observing == nil and state.wpTimer:ready() then
        pickNewWaypoint()
    end

    -- Steer toward target + avoidance.
    if state.target then
        local p  = bodyPos()
        local to = vSub(state.target, p)
        local dist = vLen(to)
        local dir  = vNorm(to)

        -- Desired velocity (horizontal only, keep altitude via hover PID).
        local speed = math.min(6.0, dist * 0.8)
        local desiredVel = vScale(dir, speed)

        local vel = bodyVelocity()
        local err = vSub(desiredVel, vel)

        -- Horizontal impulse (we don't touch Y here; hover PID does Y).
        local impulse = { err[1] * 4.0, 0, err[3] * 4.0 }

        -- Avoidance override.
        local avoid = avoidanceSteer(p, bodyForward())
        impulse[1] = impulse[1] + avoid[1] * 6.0
        impulse[2] = impulse[2] + avoid[2] * 6.0
        impulse[3] = impulse[3] + avoid[3] * 6.0

        -- TODO: API-UNCERTAIN - ApplyBodyImpulse(body, px,py,pz, ix,iy,iz)
        -- vs ApplyBodyImpulse(body, {ix,iy,iz}). We use the positional form.
        if ApplyBodyImpulse then
            ApplyBodyImpulse(state.body,
                p[1], p[2], p[3],
                impulse[1], impulse[2], impulse[3])
        end
    end
end

---------------------------------------------------------------------------
-- PHYSICS: HOVER PID + TILT STABILIZATION
---------------------------------------------------------------------------
local function updateHoverPID(dt)
    if not state.body then return end
    local p = bodyPos()
    local targetAlt = CFG.hoverTargetAlt
    if state.target then targetAlt = state.target[2] end

    local err = targetAlt - p[2]
    state.hoverInt = state.hoverInt + err * dt
    -- Anti-windup.
    if state.hoverInt >  CFG.hoverMaxIntegral then state.hoverInt =  CFG.hoverMaxIntegral end
    if state.hoverInt < -CFG.hoverMaxIntegral then state.hoverInt = -CFG.hoverMaxIntegral end
    local deriv = (err - state.hoverLastErr) / math.max(dt, 1e-3)
    state.hoverLastErr = err

    local out = CFG.hoverKp * err + CFG.hoverKi * state.hoverInt + CFG.hoverKd * deriv
    -- Clamp.
    if out >  CFG.hoverMaxImpulse then out =  CFG.hoverMaxImpulse end
    if out < -CFG.hoverMaxImpulse then out = -CFG.hoverMaxImpulse end

    -- Counteract gravity roughly: mass * g. We approximate by a constant.
    -- TODO: API-UNCERTAIN - GetBodyMass.
    local mass = 30 -- kg-ish for a small drone
    local gravityComp = mass * 9.81
    local total = gravityComp + out

    -- Apply vertical impulse at body center.
    if ApplyBodyImpulse then
        ApplyBodyImpulse(state.body,
            p[1], p[2], p[3],
            0, total * dt, 0)
    end

    -- Linear damping (horizontal) to avoid drift.
    local vel = bodyVelocity()
    if ApplyBodyImpulse then
        ApplyBodyImpulse(state.body,
            p[1], p[2], p[3],
            -vel[1] * CFG.linearDamping * mass * dt,
            0,
            -vel[3] * CFG.linearDamping * mass * dt)
    end
end

local function updateTiltStabilize(dt)
    if not state.body then return end
    -- We want the body's up vector to align with world +Y.
    local up = bodyUp()
    -- Error is cross(worldUp, bodyUp) -> gives an axis to rotate around.
    local worldUp = {0, 1, 0}
    -- axis = worldUp x bodyUp
    local axis = {
        worldUp[2]*up[3] - worldUp[3]*up[2],
        worldUp[3]*up[1] - worldUp[1]*up[3],
        worldUp[1]*up[2] - worldUp[2]*up[1],
    }
    -- magnitude of axis ~ sin(tilt angle)
    local mag = vLen(axis)
    if mag < 1e-4 then return end

    -- Angular velocity damping.
    local angVel = bodyAngularVelocity()
    local torque = {
        axis[1] * CFG.tiltKp - angVel[1] * CFG.tiltKd,
        axis[2] * CFG.tiltKp - angVel[2] * CFG.tiltKd,
        axis[3] * CFG.tiltKp - angVel[3] * CFG.tiltKd,
    }
    -- Clamp.
    for i = 1, 3 do
        if torque[i] >  CFG.tiltMaxAngular then torque[i] =  CFG.tiltMaxAngular end
        if torque[i] < -CFG.tiltMaxAngular then torque[i] = -CFG.tiltMaxAngular end
    end

    local p = bodyPos()
    -- TODO: API-UNCERTAIN - ApplyBodyAngularImpulse signature.
    -- Common form: ApplyBodyAngularImpulse(body, ix, iy, iz).
    if ApplyBodyAngularImpulse then
        ApplyBodyAngularImpulse(state.body, torque[1], torque[2], torque[3])
    elseif ApplyBodyImpulse then
        -- Fallback: approximate by applying a pair of linear impulses.
        -- (Less accurate, but keeps the drone flyable.)
        ApplyBodyImpulse(state.body,
            p[1], p[2]+0.2, p[3],
            torque[1], torque[2], torque[3])
    end
end

---------------------------------------------------------------------------
-- MANUAL MODE
---------------------------------------------------------------------------
local function updateManual(now, dt)
    if not state.body then return end

    -- Mouse look.
    -- TODO: API-UNCERTAIN - InputValue("mouse.dx") / ("mouse.dy") exist.
    local mdx = (InputValue and InputValue("mouse.dx")) or 0
    local mdy = (InputValue and InputValue("mouse.dy")) or 0
    state.yaw   = state.yaw   - mdx * CFG.mouseSens
    state.pitch = state.pitch - mdy * CFG.mouseSens
    -- Clamp pitch.
    if state.pitch >  1.3 then state.pitch =  1.3 end
    if state.pitch < -1.3 then state.pitch = -1.3 end

    -- Build a desired orientation quaternion from yaw/pitch.
    -- TODO: API-UNCERTAIN - QuatAxisAngle / QuatMultiply.
    local qYaw = QuatAxisAngle and QuatAxisAngle(0,1,0, state.yaw)   or {0,0,0,1}
    local qPit = QuatAxisAngle and QuatAxisAngle(1,0,0, state.pitch) or {0,0,0,1}
    local desiredRot = qYaw
    if QuatMultiply then desiredRot = QuatMultiply(qYaw, qPit) end

    -- Set body transform directly (manual overrides physics).
    local p = bodyPos()

    -- Movement input in body-local frame.
    local fwd   = (InputDown and InputDown("w")) and 1 or 0
    local back  = (InputDown and InputDown("s")) and 1 or 0
    local left  = (InputDown and InputDown("a")) and 1 or 0
    local right = (InputDown and InputDown("d")) and 1 or 0
    local up    = (InputDown and InputDown("space")) and 1 or 0
    local down  = (InputDown and InputDown("ctrl"))  and 1 or 0

    -- Local direction.
    local lx = (right - left)
    local ly = (up - down)
    local lz = (fwd - back)

    -- Rotate by desired orientation to get world direction.
    local localDir = { lx, ly, lz }
    local worldDir
    if QuatRotateVec then
        local d = QuatRotateVec(desiredRot, localDir[1], localDir[2], localDir[3])
        worldDir = { d[1] or d.x, d[2] or d.y, d[3] or d.z }
    else
        worldDir = localDir
    end

    -- Move by teleporting transform a little each frame (smooth).
    local step = CFG.manualAccel * dt
    p[1] = p[1] + worldDir[1] * step
    p[2] = p[2] + worldDir[2] * step
    p[3] = p[3] + worldDir[3] * step

    -- Floor clamp.
    if p[2] < 0.5 then p[2] = 0.5 end

    -- TODO: API-UNCERTAIN - SetBodyTransform(body, transform).
    if SetBodyTransform then
        SetBodyTransform(state.body, { pos = p, rot = desiredRot })
    end

    -- Zero out velocities to avoid physics fighting us.
    if SetBodyVelocity then
        SetBodyVelocity(state.body, 0, 0, 0)
    end
    if SetBodyAngularVelocity then
        SetBodyAngularVelocity(state.body, 0, 0, 0)
    end

    -- FPV camera at the front camera module.
    local camPos = { p[1] + 0.16, p[2] + 0.02, p[3] }
    -- Build a camera transform looking along desired forward.
    -- TODO: API-UNCERTAIN - QuatLookAt or similar.
    local camFwd
    if QuatRotateVec then
        local f = QuatRotateVec(desiredRot, 1, 0, 0)
        camFwd = { f[1] or f.x, f[2] or f.y, f[3] or f.z }
    else
        camFwd = {1,0,0}
    end
    -- TODO: API-UNCERTAIN - SetCameraTransform(transform, flags).
    if SetCameraTransform then
        SetCameraTransform({ pos = camPos, rot = desiredRot }, 0)
    end
end

---------------------------------------------------------------------------
-- MODE TOGGLE
---------------------------------------------------------------------------
local function checkModeToggle()
    -- TODO: API-UNCERTAIN - InputPressed key names ("f" vs "key.f").
    if InputPressed and InputPressed("f") then
        state.manual = not state.manual
        if state.manual then
            Autobots.Toast.show("Manual control: WASD/Space/Ctrl, mouse look. F to exit.",
                                4.0, CFG.ledScan)
        else
            Autobots.Toast.show("AI control resumed.", 2.5, CFG.ledPatrol)
            setLedColor(CFG.ledPatrol)
        end
    end
end

---------------------------------------------------------------------------
-- SAFETY
---------------------------------------------------------------------------
local function updateSafety(now, dt)
    if not state.body then return end
    local up = bodyUp()
    -- If up dot worldUp < 0, we're upside down.
    local upright = up[2]
    local h = Autobots.GetVehicleHealth(state.selfHandle)

    if upright < 0.2 or h < 0.1 then
        if state.flipStart == nil then state.flipStart = now end
        if now - state.flipStart > CFG.flipTimeout then
            state.dead = true
            setLedColor(CFG.ledError)
            Autobots.Toast.show("Drone: fault - AI halted.", 4.0, CFG.ledError)
        end
    else
        state.flipStart = nil
    end

    if h <= 0 then
        state.dead = true
        setLedColor(CFG.ledError)
    end
end

---------------------------------------------------------------------------
-- CALLBACKS
---------------------------------------------------------------------------
function tick(dt)
    local now = GetTime and GetTime() or 0
    state.lastTime = now

    if not state.body then return end
    if state.dead then return end

    checkModeToggle()

    if state.manual then
        updateManual(now, dt)
    else
        updateAI(now, dt)
        updateHoverPID(dt)
        updateTiltStabilize(dt)
    end

    updateSafety(now, dt)

    -- Spin props visually (just rotate shapes around local Y).
    state.propPhase = state.propPhase + dt * 60
    for _, s in ipairs(state.propShapes) do
        -- TODO: API-UNCERTAIN - SetShapeTransform signature.
        if GetShapeTransform and SetShapeTransform then
            local t = GetShapeTransform(s)
            if t and t.pos then
                -- TODO: API-UNCERTAIN - QuatAxisAngle for prop spin.
                local q = QuatAxisAngle and QuatAxisAngle(0,1,0, state.propPhase) or t.rot
                SetShapeTransform(s, { pos = t.pos, rot = q })
            end
        end
    end
    if InputPressed and InputPressed("f6") then Autobots.Debug.toggle() end
end

function draw(dt)
    -- Toasts.
    -- TODO: API-UNCERTAIN - GetDt in Draw; usually Draw has no dt arg.
    -- We approximate dt from last Update.
    local dt = 1/60
    Autobots.Toast.draw(dt)

    -- HUD hint for manual toggle.
    if UiPush then
        UiPush()
            UiTranslate(20, 20)
            UiAlign("left top")
            UiFont("bold.ttf", 16)
            UiColor(1, 1, 1, 0.85)
            if state.manual then
                UiText("DRONE MANUAL: WASD / Space / Ctrl / Mouse - [F] exit")
            else
                UiText("DRONE AI - [F] take manual control")
            end
        UiPop()
    end

    -- Debug overlay.
    if Autobots.Debug.enabled and state.body then
        local p = bodyPos()
        Autobots.Debug.print(string.format(
            "drone pos=(%.1f,%.1f,%.1f) manual=%s dead=%s target=%s",
            p[1], p[2], p[3],
            tostring(state.manual), tostring(state.dead),
            state.target and string.format("(%.1f,%.1f,%.1f)",
                state.target[1], state.target[2], state.target[3]) or "none"))
        if state.target then
            Autobots.Debug.line(
                {x=p[1],y=p[2],z=p[3]},
                {x=state.target[1],y=state.target[2],z=state.target[3]},
                {1,1,0})
        end
    end
end