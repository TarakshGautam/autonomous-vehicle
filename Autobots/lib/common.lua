--[[
    AutoBots - shared helpers (common.lua)  [v2 - debugged]

    [FIX B1] ARCHITECTURE: Teardown runs every <script> in its OWN isolated
    Lua state. Nothing loaded via main.xml is visible to drone.lua/scout.lua.
    This file is a library — each AutoBots script must pull it in with:

        #include "../lib/common.lua"

    Cross-script communication happens ONLY through the registry (shared per
    level). SESSION SAFETY: GetTime() restarts at 0 on each level load while
    level.* keys persist, so every time comparison below tolerates session
    restarts (negative elapsed times, future timestamps, far-future expiries).
]]

-- Guard against double-include within the same Lua state.
if AutobotsCommonLoaded then return end
AutobotsCommonLoaded = true

-- Namespace everything under "Autobots" to avoid polluting globals.
Autobots = Autobots or {}

---------------------------------------------------------------------------
-- 1. TIMER HELPER
---------------------------------------------------------------------------
-- Usage:
--   local t = Autobots.MakeTimer(intervalSeconds)
--   if t:ready() then ... end      -- true once per interval
--   t:reset()                      -- force reset
--   t:setInterval(newSec)
-- NOTE [B13]: `last` starts at 0, so the first ready() fires immediately
-- once game time >= interval. That is intentional (bots act promptly after
-- spawn); stagger instances by jittering .last if needed.
---------------------------------------------------------------------------
function Autobots.MakeTimer(interval)
    local self = {
        interval = interval or 1.0,
        last     = 0,
        now      = 0,
    }

    function self:update(now)
        self.now = now
    end

    -- Returns true once per interval. Automatically advances last.
    function self:ready()
        if self.now - self.last >= self.interval then
            self.last = self.now
            return true
        end
        return false
    end

    function self:reset()
        self.last = self.now
    end

    function self:setInterval(sec)
        self.interval = sec
    end

    return self
end

-- A simple cooldown: call .fire() -> returns true if cooldown elapsed.
function Autobots.MakeCooldown(seconds)
    local self = {
        duration = seconds or 1.0,
        readyAt  = 0,
    }
    function self:fire(now)
        if now >= self.readyAt then
            self.readyAt = now + self.duration
            return true
        end
        return false
    end
    function self:remaining(now)
        local r = self.readyAt - now
        return r > 0 and r or 0
    end
    return self
end

---------------------------------------------------------------------------
-- 2. REPORT SYSTEM (registry-backed)
---------------------------------------------------------------------------
-- Registry layout:
--   level.autobots.report.<id>.targetVehicleId   (string)
--   level.autobots.report.<id>.health            (float 0..1)
--   level.autobots.report.<id>.status            (string)
--   level.autobots.report.<id>.position          (string "x,y,z")
--   level.autobots.report.<id>.time              (float)
--   level.autobots.report.<id>.reporter          (string)
--   level.autobots.report.<id>.handled           (bool)
--   level.autobots.report.<id>.scoutVerified     (bool)   [optional]
--   level.autobots.report.<id>.reasons           (string) [optional]
--
--   level.autobots.lastReport.<vehicleId>        (float, last post time)
--   level.autobots.lastHealth.<vehicleId>        (float, health at last post)
--   level.autobots.idCounter                     (int, shared id counter)
--   level.autobots.reportIndex                   (legacy comma-list of ids)
-- NOTE [B13]: registry string values are length-limited; keep reasons short.
---------------------------------------------------------------------------

Autobots.Report = Autobots.Report or {}
local Report = Autobots.Report

Report.DEDUP_WINDOW       = 60.0    -- seconds
Report.REPORT_MAX_AGE     = 300.0   -- [FIX B8] ignore/prune reports older than this
Report.PREFIX             = "level.autobots.report."
Report.LAST_PREFIX        = "level.autobots.lastReport."
Report.LAST_HEALTH_PREFIX = "level.autobots.lastHealth."
Report.INDEX_KEY          = "level.autobots.reportIndex"
Report.ID_COUNTER_KEY     = "level.autobots.idCounter"   -- [FIX B7]

-- Fallback counter only used if the registry int API is unavailable.
local _reportCounter = 0

-- Generate a short unique id.
-- [FIX B7] A per-script local counter collides across scripts (drone and
-- scout would both mint "r_<ms>_1"). The registry counter is shared, and
-- Teardown runs scripts sequentially on the main thread, so read-then-write
-- is collision-free.
local function makeReportId()
    local t = (GetTime and GetTime()) or 0
    local n
    if GetInt and SetInt then
        n = GetInt(Report.ID_COUNTER_KEY) + 1
        SetInt(Report.ID_COUNTER_KEY, n)
    else
        _reportCounter = _reportCounter + 1
        n = _reportCounter
    end
    return string.format("r_%d_%d", math.floor(t * 1000), n)
end

local function vec3ToString(x, y, z)
    return string.format("%.2f,%.2f,%.2f", x or 0, y or 0, z or 0)
end

local function stringToVec3(s)
    if not s then return 0, 0, 0 end
    local x, y, z = s:match("([^,]+),([^,]+),([^,]+)")
    return tonumber(x) or 0, tonumber(y) or 0, tonumber(z) or 0
end

-- [FIX B9] Accept both named tables {x=,y=,z=} AND Teardown Vec arrays
-- ([1],[2],[3]) — the old code silently wrote 0,0,0 for Vec inputs.
local function posToXYZ(position)
    if type(position) == "table" then
        return position.x or position[1] or 0,
               position.y or position[2] or 0,
               position.z or position[3] or 0
    end
    return position or 0, 0, 0
end

-- Classify health into a status string.
-- (Legacy drone semantics kept unchanged on purpose.)
function Report.classifyHealth(h)
    if h <= 0.05 then return "destroyed" end
    if h <= 0.25 then return "critical"  end
    if h <= 0.60 then return "damaged"   end
    -- above 0.60 but below 0.99 -> "stuck" is a reasonable default
    -- (the drone can't tell why it's slightly off; the scout will refine).
    return "stuck"
end

-- [FIX B6] A stored timestamp from a PREVIOUS session (GetTime restarted)
-- must never count as "recent". time > now  -> previous session.
local function reportStale(time, now)
    return time > now or (now - time) > Report.REPORT_MAX_AGE
end

-- Post a new report. Returns the id, or nil if dedup blocked it.
--   vehicleId  : string/number (vehicle handle, stringified)
--   health     : number 0..1
--   position   : {x,y,z} table, Vec array, or x number
--   reporter   : "drone" | "scout"
--   now        : current game time (optional, defaults to GetTime())
--   status     : optional explicit status (overrides classifyHealth)
--   extras     : optional { force=bool, reasons=table|string }
-- Old 5-arg drone calls behave exactly as before.
function Report.PostReport(vehicleId, health, position, reporter, now, status, extras)
    if not vehicleId then return nil end
    now    = now or (GetTime and GetTime()) or 0
    extras = extras or {}

    local lastKey = Report.LAST_PREFIX .. tostring(vehicleId)
    if not extras.force and HasKey(lastKey) then
        local elapsed = now - GetFloat(lastKey)
        -- [FIX B6] negative elapsed = stored time is from a previous
        -- session (GetTime restarted at 0). Never let that block posts.
        if elapsed >= 0 and elapsed < Report.DEDUP_WINDOW then
            return nil
        end
    end

    local id  = makeReportId()
    local key = Report.PREFIX .. id
    local px, py, pz = posToXYZ(position)

    SetString(key .. ".targetVehicleId", tostring(vehicleId))
    SetFloat (key .. ".health",          health or 0)
    -- Explicit status wins; otherwise legacy health classification.
    SetString(key .. ".status",          status or Report.classifyHealth(health or 0))
    SetString(key .. ".position",        vec3ToString(px, py, pz))
    SetFloat (key .. ".time",            now)
    SetString(key .. ".reporter",        reporter or "drone")
    SetBool  (key .. ".handled",         false)
    -- Optional fields (absent/empty for plain drone reports).
    SetBool  (key .. ".scoutVerified",   reporter == "scout")
    if extras.reasons then
        -- [FIX B12] tolerate a plain string; keep values short.
        local r = extras.reasons
        SetString(key .. ".reasons",
                  type(r) == "table" and table.concat(r, ",") or tostring(r))
    end

    SetFloat(lastKey, now)
    SetFloat(Report.LAST_HEALTH_PREFIX .. tostring(vehicleId), health or 0)

    -- Legacy comma index kept for backward compatibility. GetOpenReports
    -- unions it with ListKeys() results, so neither alone is a weak point.
    local idx = GetString(Report.INDEX_KEY) or ""
    if idx == "" then idx = id else idx = idx .. "," .. id end
    SetString(Report.INDEX_KEY, idx)

    return id
end

-- [FIX B3] Verified Scout diagnosis supersedes any open report (drone
-- quick-scan or older scout pass) for the same vehicle, bypasses dedup,
-- and carries the explicit status + reasons.
function Report.PostScoutReport(vehicleId, health, position, status, reasons, now)
    if not vehicleId then return nil end
    now = now or (GetTime and GetTime()) or 0
    for _, r in ipairs(Report.GetOpenReports()) do
        if r.targetVehicleId == tostring(vehicleId) then
            Report.MarkHandled(r.id)   -- replaced by the verified report
        end
    end
    return Report.PostReport(vehicleId, health, position, "scout", now, status,
                             { force = true, reasons = reasons })
end

-- [FIX B8] Collect report ids from BOTH ListKeys and the legacy index,
-- normalized and deduped — robust against whatever shape ListKeys returns
-- (relative child names, full keys, or descendant keys).
local function collectReportIds()
    local seen, ids = {}, {}
    if ListKeys then
        for _, k in ipairs(ListKeys("level.autobots.report") or {}) do
            local id = k
            if id:sub(1, #Report.PREFIX) == Report.PREFIX then
                id = id:sub(#Report.PREFIX + 1)
            end
            id = id:match("^[^.]+")
            if id and not seen[id] then
                seen[id] = true
                ids[#ids + 1] = id
            end
        end
    end
    for id in (GetString(Report.INDEX_KEY) or ""):gmatch("[^,]+") do
        if not seen[id] then
            seen[id] = true
            ids[#ids + 1] = id
        end
    end
    return ids
end

-- Return a list of open (not handled, not stale) reports as tables.
function Report.GetOpenReports()
    local now = (GetTime and GetTime()) or 0
    local out = {}
    for _, id in ipairs(collectReportIds()) do
        local key = Report.PREFIX .. id
        if HasKey(key .. ".targetVehicleId") and not GetBool(key .. ".handled") then
            local t = GetFloat(key .. ".time")
            if not reportStale(t, now) then   -- [FIX B6/B8]
                local px, py, pz = stringToVec3(GetString(key .. ".position"))
                table.insert(out, {
                    id              = id,
                    targetVehicleId = GetString(key .. ".targetVehicleId"),
                    health          = GetFloat(key .. ".health"),
                    status          = GetString(key .. ".status"),
                    position = { x = px, y = py, z = pz },
                    time            = t,
                    reporter        = GetString(key .. ".reporter"),
                    reasons         = GetString(key .. ".reasons"),     -- "" if unset
                    scoutVerified   = GetBool(key .. ".scoutVerified"),
                })
            end
        end
    end
    return out
end

-- Mark a report as handled.
function Report.MarkHandled(id)
    if not id then return end
    SetBool(Report.PREFIX .. id .. ".handled", true)
end

-- [ADDED] Explicitly set the reasons field on an existing report id.
-- Used by Repair Man escalation so tests and other bots can reliably read
-- level.autobots.report.<id>.reasons.
function Report.SetReasons(id, reasons)
    if not id or reasons == nil then return end

    local key = Report.PREFIX .. id
    local s

    if type(reasons) == "table" then
        s = table.concat(reasons, ",")
    else
        s = tostring(reasons)
    end

    SetString(key .. ".reasons", s)
end



-- [FIX B8] Delete handled/stale reports and rebuild the legacy index.
-- Call occasionally (e.g. from a bot's scan tick), never per frame.
-- Returns number of reports removed.
function Report.Prune(now)
    now = now or (GetTime and GetTime()) or 0
    local removed, keep = 0, {}
    for _, id in ipairs(collectReportIds()) do
        local key  = Report.PREFIX .. id
        local dead = not HasKey(key .. ".targetVehicleId")
                  or GetBool(key .. ".handled")
                  or reportStale(GetFloat(key .. ".time"), now)
        if dead then
            if ClearKey then ClearKey(key) end   -- removes the whole subtree
            removed = removed + 1
        else
            keep[#keep + 1] = id
        end
    end
    SetString(Report.INDEX_KEY, table.concat(keep, ","))
    return removed
end

-- [FIX B10] Actually reset ALL AutoBots registry state (old version only
-- cleared the legacy index, so tests leaked reports across runs).
function Report._resetForTests()
    _reportCounter = 0
    if ListKeys and ClearKey then
        for _, name in ipairs(ListKeys("level.autobots") or {}) do
            ClearKey("level.autobots." .. name)
        end
    end
    SetString(Report.INDEX_KEY, "")
end

---------------------------------------------------------------------------
-- 3. VEHICLE CONDITION HELPER
---------------------------------------------------------------------------
-- [FIX B2] CRITICAL rewrite:
--  * GetVehicleMaxHealth does NOT exist. The old code divided by a phantom
--    1000, so a healthy vehicle (health 1.0) read as 0.001 = "destroyed".
--  * GetVehicleHealth is the real direct API. Normalize defensively: the
--    API returns 0..1; if a build ever returns 0..100, rescale. Healthy
--    (1 or 100) maps to 1.0 either way.
--  * GetBodyHealth/GetBodyMaxHealth fallback removed (unverified API).
--  * Invalid/deleted handle -> 0 (destroyed), not 1.
function Autobots.GetVehicleHealth(vehicle)
    if not vehicle or vehicle == 0 then return 1 end
    if IsHandleValid and not IsHandleValid(vehicle) then return 0 end
    if GetVehicleHealth then
        local h = GetVehicleHealth(vehicle)
        if h > 1.0 then h = h / 100.0 end
        if h < 0 then h = 0 elseif h > 1 then h = 1 end
        return h
    end
    return 1 -- no confirmed fallback API; GetVehicleHealth is expected
end

-- Hysteresis: only treat as damaged when we cross below 0.99,
-- and only clear when we recover above 0.995.
-- CAUTION: callers must persist `wasDamaged` per vehicle for the hysteresis
-- to mean anything; passing a freshly computed comparison defeats it.
Autobots.DAMAGE_THRESHOLD_LOW  = 0.99
Autobots.DAMAGE_THRESHOLD_HIGH = 0.995

function Autobots.IsDamaged(vehicle, wasDamaged)
    local h = Autobots.GetVehicleHealth(vehicle)
    if wasDamaged then
        return h < Autobots.DAMAGE_THRESHOLD_HIGH
    else
        return h < Autobots.DAMAGE_THRESHOLD_LOW
    end
end

---------------------------------------------------------------------------
-- 4. DEBUG HELPERS
---------------------------------------------------------------------------
Autobots.Debug = Autobots.Debug or { enabled = false }

function Autobots.Debug.toggle()
    Autobots.Debug.enabled = not Autobots.Debug.enabled
end

-- [FIX B4] Real signatures take Vec3 TABLES, not scalars:
--   DebugLine(p0, p1, r, g, b [, alpha])
--   DebugCross(pos, size, r, g, b)
-- Inputs may be {x=,y=,z=} tables or Teardown Vec arrays ([1],[2],[3]).
local function vec3Of(p)
    if not p then return nil end
    local x = p.x or p[1] or 0
    local y = p.y or p[2] or 0
    local z = p.z or p[3] or 0
    if Vec then return Vec(x, y, z) end
    return { x, y, z }
end

function Autobots.Debug.line(a, b, color)
    if not Autobots.Debug.enabled or not DebugLine then return end
    local va, vb = vec3Of(a), vec3Of(b)
    if not va or not vb then return end
    local c = color or { 1, 1, 1 }
    DebugLine(va, vb, c[1], c[2], c[3], c[4])   -- c[4] (alpha) optional/nil
end

function Autobots.Debug.cross(p, size, color)
    if not Autobots.Debug.enabled or not DebugCross then return end
    local vp = vec3Of(p)
    if not vp then return end
    local c = color or { 1, 1, 1 }
    DebugCross(vp, size or 0.3, c[1], c[2], c[3])
end

function Autobots.Debug.print(text)
    if not Autobots.Debug.enabled then return end
    if DebugPrint then DebugPrint(text) end
end

---------------------------------------------------------------------------
-- 5. NOTIFICATION / TOAST HELPER
---------------------------------------------------------------------------
-- Draws on-screen toasts that fade out.
-- Usage: Autobots.Toast.show("Hello", 3.0)
-- Call Autobots.Toast.draw(dt) once per frame from draw(dt).
---------------------------------------------------------------------------
Autobots.Toast = Autobots.Toast or {}
Autobots.Toast._queue = {}
Autobots.Toast._maxVisible = 4
Autobots.Toast._maxQueue   = 16   -- [FIX B11] drop oldest on overflow

function Autobots.Toast.show(text, duration, color)
    local q = Autobots.Toast._queue
    if #q >= Autobots.Toast._maxQueue then
        table.remove(q, 1)
    end
    table.insert(q, {
        text     = text or "",
        duration = duration or 3.0,
        age      = 0,
        color    = color or { 1, 1, 1 },
    })
end

function Autobots.Toast.draw(dt)
    dt = dt or 1 / 60   -- [FIX B11]
    local q = Autobots.Toast._queue
    if #q == 0 then return end

    -- Age all toasts.
    for i = #q, 1, -1 do
        q[i].age = q[i].age + dt
        if q[i].age >= q[i].duration then
            table.remove(q, i)
        end
    end

    local n = math.min(#q, Autobots.Toast._maxVisible)
    if not UiPush then return end

    UiPush()
        -- [FIX B5] UiGetScreenWidth/Height do not exist; UiWidth/UiHeight
        -- are the real canvas-size functions (fallback kept for safety).
        local sh = (UiHeight and UiHeight()) or 720
        UiTranslate(20, sh - 40)
        UiAlign("left bottom")
        UiFont("bold.ttf", 18)

        for i = 1, n do
            local t = q[i]
            local remaining = t.duration - t.age
            local alpha = remaining < 0.8 and (remaining / 0.8) or 1
            alpha = math.max(0, math.min(1, alpha))

            if UiTextOutline then UiTextOutline(0, 0, 0, alpha) end
            UiColor(t.color[1], t.color[2], t.color[3], alpha)
            UiText(t.text)
            UiTranslate(0, -24)
        end
    UiPop()
end

---------------------------------------------------------------------------
-- 6. TARGET CLAIMS (registry-backed, multi-scout safety)   [FIX B3 - NEW]
---------------------------------------------------------------------------
--   level.autobots.claim.<vehicleId>.owner    (string)
--   level.autobots.claim.<vehicleId>.expires  (float, game time)
-- Teardown runs all scripts sequentially on the main thread, so a
-- read-then-write inside one tick is effectively atomic across scripts.
---------------------------------------------------------------------------
Autobots.Claim = Autobots.Claim or {}
local Claim = Autobots.Claim

Claim.PREFIX       = "level.autobots.claim."
-- [FIX B6] Any expiry further in the future than this cannot have been set
-- in the current session (max sane TTL is ~60 s); treat as stale leftover.
Claim.MAX_TTL_SKEW = 120.0

local function claimAlive(k, now)
    local exp = GetFloat(k .. ".expires")
    if exp <= now then return false end
    if exp > now + Claim.MAX_TTL_SKEW then return false end
    return true
end

function Claim.Try(vehicleId, owner, now, ttl)
    local k   = Claim.PREFIX .. tostring(vehicleId)
    local cur = GetString(k .. ".owner")      -- "" when unset (real API)
    if cur ~= "" and cur ~= owner and claimAlive(k, now) then
        return false
    end
    SetString(k .. ".owner",   owner)
    SetFloat (k .. ".expires", now + (ttl or 45))
    return true
end

function Claim.Renew(vehicleId, owner, now, ttl)
    local k = Claim.PREFIX .. tostring(vehicleId)
    if GetString(k .. ".owner") ~= owner then return false end
    SetFloat(k .. ".expires", now + (ttl or 45))
    return true
end

function Claim.Release(vehicleId, owner)
    local k = Claim.PREFIX .. tostring(vehicleId)
    if owner and GetString(k .. ".owner") ~= owner then return end
    ClearKey(k .. ".owner")
    ClearKey(k .. ".expires")
end

function Claim.Owner(vehicleId, now)
    local k = Claim.PREFIX .. tostring(vehicleId)
    if not claimAlive(k, now) then return nil end
    local o = GetString(k .. ".owner")
    if o == "" then return nil end
    return o
end

---------------------------------------------------------------------------
-- 7. DIAGNOSIS CLASSIFICATION (pure Lua, unit-testable)    [FIX B3 - NEW]
---------------------------------------------------------------------------
-- Shared by Scout (writer) and the future Repair Man (reader).
-- Precedence, documented and deliberate:
--   destroyed > critical > stuck > damaged
-- Health severity dominates; movement problems are preserved in reasons.
---------------------------------------------------------------------------
Autobots.DIAG = {
    destroyedMax = 0.05,
    criticalMax  = 0.20,
    damageMax    = 0.99,
    flippedRatio = 0.5,   -- fraction of samples tilted past threshold
    wedgedRatio  = 0.5,   -- fraction of samples boxed in AND still
    airRatio     = 0.5,   -- fraction of samples high-centered AND still
    stillRatio   = 0.8,
}

-- samples = {
--   valid, healthStart, healthEnd,
--   count, stillCount, flippedCount, wedgedCount, airCount,
--   playerThrottleNoMoveCount
-- }
-- Returns: status ("damaged"|"stuck"|"critical"|"destroyed") or nil
--          (nil = recovered during diagnosis -> caller should abort),
--          plus a reasons list.

---------------------------------------------------------------------------
-- 6B. DUMP REQUEST HELPERS [ADDED FOR DUMP TRUCK]
---------------------------------------------------------------------------
-- Registry layout, exactly as written by repairman.lua:
--   level.autobots.dump.<id>.position        (string "x,y,z")
--   level.autobots.dump.<id>.time            (float)
--   level.autobots.dump.<id>.handled         (bool)
--   level.autobots.dump.<id>.reason          (string)
--   level.autobots.dump.<id>.sourceReportId  (string)
--
--   level.autobots.dumpIndex                 (comma list of ids)
--   level.autobots.dumpCounter               (int)
--   level.autobots.dumpSpots                 (semicolon list of "x,y,z")
--
-- These helpers are intentionally reader-side only. repairman.lua still owns
-- writing dump requests through Autobots.PostDumpRequest().
---------------------------------------------------------------------------
if not Autobots.Dump then
    Autobots.Dump = {}
end

local Dump = Autobots.Dump

Dump.PREFIX      = "level.autobots.dump."
Dump.INDEX_KEY   = "level.autobots.dumpIndex"
Dump.COUNTER_KEY = "level.autobots.dumpCounter"
Dump.SPOTS_KEY   = "level.autobots.dumpSpots"

-- Dump jobs can take a while. This is longer than report max age.
Dump.MAX_AGE     = 900.0
Dump.MAX_SPOTS   = 8

-- Session-safe future timestamp skew, same idea as Claim.MAX_TTL_SKEW.
Dump.MAX_FUTURE_SKEW = 120.0

---------------------------------------------------------------------------
-- Shared vector string helpers.
-- These accept both Teardown Vec arrays ([1],[2],[3]) and named tables
-- ({x=,y=,z=}), which fixes the pasted repairman.lua position bug without
-- forcing every caller to change their table shape.
---------------------------------------------------------------------------
function Autobots.Vec3ToString(p, y, z)
    local x
    if type(p) == "table" then
        x = p.x or p[1] or 0
        y = p.y or p[2] or y or 0
        z = p.z or p[3] or z or 0
    else
        x = p or 0
        y = y or 0
        z = z or 0
    end
    return string.format("%.2f,%.2f,%.2f", x, y, z)
end

function Autobots.ParseVec3(s)
    if not s or s == "" then
        return { x = 0, y = 0, z = 0 }
    end
    local x, y, z = s:match("([^,]+),([^,]+),([^,]+)")
    return {
        x = tonumber(x) or 0,
        y = tonumber(y) or 0,
        z = tonumber(z) or 0,
    }
end

---------------------------------------------------------------------------
-- Enumerate dump ids from both ListKeys() and the legacy comma index.
---------------------------------------------------------------------------
local function collectDumpIds()
    local seen, ids = {}, {}

    if ListKeys then
        -- ListKeys parent is without trailing dot.
        local parent = Dump.PREFIX:sub(1, #Dump.PREFIX - 1)
        for _, k in ipairs(ListKeys(parent) or {}) do
            local id = k
            if id:sub(1, #Dump.PREFIX) == Dump.PREFIX then
                id = id:sub(#Dump.PREFIX + 1)
            end
            id = id:match("^[^.]+")
            if id and not seen[id] then
                seen[id] = true
                ids[#ids + 1] = id
            end
        end
    end

    for id in (GetString(Dump.INDEX_KEY) or ""):gmatch("[^,]+") do
        if not seen[id] then
            seen[id] = true
            ids[#ids + 1] = id
        end
    end

    return ids
end

---------------------------------------------------------------------------
-- List open dump requests.
-- If position is 0,0,0 and sourceReportId exists, fall back to the original
-- report position. This makes the Dump Truck resilient to the pasted
-- repairman.lua named-table/indexing bug.
---------------------------------------------------------------------------
function Dump.ListOpen(now, maxAge)
    now = now or (GetTime and GetTime()) or 0
    maxAge = maxAge or Dump.MAX_AGE

    local out = {}

    for _, id in ipairs(collectDumpIds()) do
        local key = Dump.PREFIX .. id

        if HasKey(key .. ".time") and not GetBool(key .. ".handled") then
            local t = GetFloat(key .. ".time")

            -- Session restart tolerance:
            --   - future timestamps beyond sane skew are stale leftovers
            --   - very old requests are ignored
            local stale =
                (t > now + Dump.MAX_FUTURE_SKEW) or
                ((now - t) > maxAge)

            if not stale then
                local pos = Autobots.ParseVec3(GetString(key .. ".position"))

                -- Compatibility fallback for zeroed positions.
                if pos.x == 0 and pos.y == 0 and pos.z == 0 then
                    local src = GetString(key .. ".sourceReportId")
                    if src ~= "" and Report and Report.PREFIX then
                        local reportPos = Autobots.ParseVec3(
                            GetString(Report.PREFIX .. src .. ".position")
                        )
                        if reportPos.x ~= 0 or reportPos.y ~= 0 or reportPos.z ~= 0 then
                            pos = reportPos
                        end
                    end
                end

                out[#out + 1] = {
                    id             = id,
                    position       = pos,
                    time           = t,
                    reason         = GetString(key .. ".reason"),
                    sourceReportId = GetString(key .. ".sourceReportId"),
                }
            end
        end
    end

    return out
end

---------------------------------------------------------------------------
-- Mark a dump request handled.
---------------------------------------------------------------------------
function Dump.MarkHandled(id)
    if not id then return end
    SetBool(Dump.PREFIX .. id .. ".handled", true)
end

---------------------------------------------------------------------------
-- Prune handled/stale dump requests and rebuild the legacy index.
-- Call occasionally, never per frame.
---------------------------------------------------------------------------
function Dump.Prune(now)
    now = now or (GetTime and GetTime()) or 0

    local removed, keep = 0, {}

    for _, id in ipairs(collectDumpIds()) do
        local key = Dump.PREFIX .. id
        local dead =
            not HasKey(key .. ".time") or
            GetBool(key .. ".handled") or
            (GetFloat(key .. ".time") > now + Dump.MAX_FUTURE_SKEW) or
            ((now - GetFloat(key .. ".time")) > Dump.MAX_AGE)

        if dead then
            if ClearKey then ClearKey(key) end
            removed = removed + 1
        else
            keep[#keep + 1] = id
        end
    end

    SetString(Dump.INDEX_KEY, table.concat(keep, ","))
    return removed
end

---------------------------------------------------------------------------
-- Shared dump-spot memory.
-- Stored as semicolon-separated "x,y,z" entries, newest first.
---------------------------------------------------------------------------
function Dump.GetSpots()
    local out = {}
    local s = GetString(Dump.SPOTS_KEY) or ""

    for part in s:gmatch("[^;]+") do
        local x, y, z = part:match("([^,]+),([^,]+),([^,]+)")
        if x then
            out[#out + 1] = {
                x = tonumber(x) or 0,
                y = tonumber(y) or 0,
                z = tonumber(z) or 0,
            }
        end
    end

    return out
end

function Dump.AddSpot(pos)
    local list = Dump.GetSpots()
    local out = { Autobots.Vec3ToString(pos) }

    for i = 1, math.min(Dump.MAX_SPOTS - 1, #list) do
        out[#out + 1] = string.format(
            "%.2f,%.2f,%.2f",
            list[i].x or list[i][1] or 0,
            list[i].y or list[i][2] or 0,
            list[i].z or list[i][3] or 0
        )
    end

    SetString(Dump.SPOTS_KEY, table.concat(out, ";"))
end

function Autobots.ClassifyDiagnosis(s)
    local reasons = {}
    local h = s.healthEnd or 0
    local n = math.max(1, s.count or 0)

    local flipped = (s.flippedCount or 0) / n >= Autobots.DIAG.flippedRatio
    local still   = (s.stillCount   or 0) / n >= Autobots.DIAG.stillRatio
    local wedged  = still and (s.wedgedCount or 0) / n >= Autobots.DIAG.wedgedRatio
    local air     = still and (s.airCount    or 0) / n >= Autobots.DIAG.airRatio
    local noMove  = (s.playerThrottleNoMoveCount or 0) >= 2

    if s.valid == false or h <= Autobots.DIAG.destroyedMax then
        reasons[#reasons + 1] = (s.valid == false) and "target-lost" or "health-zero"
        return "destroyed", reasons
    end

    if h <= Autobots.DIAG.criticalMax then
        reasons[#reasons + 1] = "critical-health"
        if flipped then reasons[#reasons + 1] = "flipped" end
        if wedged  then reasons[#reasons + 1] = "wedged"  end
        return "critical", reasons
    end

    if flipped then reasons[#reasons + 1] = "flipped" end
    if wedged  then reasons[#reasons + 1] = "wedged"  end
    if air     then reasons[#reasons + 1] = "wheels-off-ground" end
    if noMove  then reasons[#reasons + 1] = "throttle-no-move" end
    if flipped or wedged or air or noMove then
        return "stuck", reasons
    end

    if h < Autobots.DIAG.damageMax then
        if s.healthStart and h < s.healthStart - 0.02 then
            reasons[#reasons + 1] = "worsening"
        else
            reasons[#reasons + 1] = "condition-drop"
        end
        return "damaged", reasons
    end

    -- Fully healthy again (repaired mid-diagnosis): no report, abort.
    return nil, { "recovered" }
end