--[[
    Plain-Lua 5.1 mock test for Repair Man logic.
    Run with:  lua tests/test_repairman.lua
]]

---------------------------------------------------------------------------
-- 0. Path resolution (relative to this file, not cwd)
---------------------------------------------------------------------------
local function scriptDir()
    local info = debug.getinfo(1, "S")
    local path = info.source:match("^@(.+)[/\\]") or "."
    return path
end

local BASE = scriptDir() .. "/.."  -- tests/ -> Autobots/

---------------------------------------------------------------------------
-- 1. Teardown API MOCKS
---------------------------------------------------------------------------
local REG = {}
local function HasKey(k)     return REG[k] ~= nil end
local function GetString(k)  return REG[k] or "" end
local function SetString(k,v) REG[k] = tostring(v) end
local function GetFloat(k)   return tonumber(REG[k]) or 0 end
local function SetFloat(k,v) REG[k] = tostring(v) end
local function GetBool(k)    return REG[k] == "true" end
local function SetBool(k,v)  REG[k] = v and "true" or "false" end
local function GetInt(k)     return tonumber(REG[k]) or 0 end
local function SetInt(k,v)   REG[k] = tostring(math.floor(v)) end
local function ClearKey(k)   REG[k] = nil end
local function ListKeys(prefix)
    local out = {}
    local seen = {}
    for k, _ in pairs(REG) do
        if k:sub(1, #prefix) == prefix then
            local rest = k:sub(#prefix + 1)
            local leaf = rest:match("^[^.]+")
            if leaf and not seen[leaf] then
                seen[leaf] = true
                out[#out + 1] = leaf
            end
        end
    end
    return out
end

local _now = 100.0
local function GetTime() return _now end
local function advance(dt) _now = _now + dt end

local function Vec(x, y, z) return { x or 0, y or 0, z or 0 } end

_G.HasKey = HasKey; _G.GetString = GetString; _G.SetString = SetString
_G.GetFloat = GetFloat; _G.SetFloat = SetFloat; _G.GetBool = GetBool
_G.SetBool = SetBool; _G.GetInt = GetInt; _G.SetInt = SetInt
_G.ClearKey = ClearKey; _G.ListKeys = ListKeys; _G.GetTime = GetTime
_G.Vec = Vec

---------------------------------------------------------------------------
-- 2. Load common.lua
---------------------------------------------------------------------------
dofile(BASE .. "/lib/common.lua")

---------------------------------------------------------------------------
-- 3. Re-implement pure logic for testing
---------------------------------------------------------------------------
local SEVERITY_RANK = {
    damaged   = 0,
    stuck     = 1,
    critical  = 2,
    destroyed = 3,
}
local ACTION_FOR_STATUS = {
    stuck     = "liftAndMove",
    critical  = "chainsaw",
    destroyed = "callDump",
    damaged   = nil,
}

local function distXZ(a, b)
    local ax = a.x or a[1] or 0
    local az = a.z or a[3] or 0
    local bx = b.x or b[1] or 0
    local bz = b.z or b[3] or 0
    local dx, dz = ax - bx, az - bz
    return math.sqrt(dx * dx + dz * dz)
end

local SCAN_RADIUS = 180.0

local function pickBestReport(selfPos)
    local best, bestScore = nil, -1
    for _, r in ipairs(Autobots.Report.GetOpenReports()) do
        local action = ACTION_FOR_STATUS[r.status]
        if action then
            local d = distXZ(selfPos, r.position)
            if d <= SCAN_RADIUS then
                local held = Autobots.Claim.Owner(r.targetVehicleId, _now)
                if not held then
                    local score = SEVERITY_RANK[r.status] * 1000
                                + (r.scoutVerified and 50 or 0)
                                - d / SCAN_RADIUS * 10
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

local DUMP_PREFIX = "level.autobots.dump."
local DUMP_INDEX  = "level.autobots.dumpIndex"
local _dumpC = 0
local function vec3s(x, y, z)
    return string.format("%.2f,%.2f,%.2f", x, y, z)
end
local function postDump(position, reason, sourceReportId)
    _dumpC = _dumpC + 1
    local id = string.format("d_%d_%d", math.floor(_now * 1000), _dumpC)
    local k = DUMP_PREFIX .. id
    SetString(k .. ".position",       vec3s(position[1], position[2], position[3]))
    SetFloat (k .. ".time",           _now)
    SetBool  (k .. ".handled",        false)
    SetString(k .. ".reason",         reason or "demolished")
    SetString(k .. ".sourceReportId", sourceReportId or "")
    local idx = GetString(DUMP_INDEX) or ""
    if idx == "" then idx = id else idx = idx .. "," .. id end
    SetString(DUMP_INDEX, idx)
    return id
end

---------------------------------------------------------------------------
-- 4. Test harness
---------------------------------------------------------------------------
local passed, failed = 0, 0
local function check(name, cond, msg)
    if cond then
        passed = passed + 1
        print("  PASS  " .. name)
    else
        failed = failed + 1
        print("  FAIL  " .. name .. "  -- " .. (msg or ""))
    end
end

local function reset()
    for k, _ in pairs(REG) do REG[k] = nil end
    _now = 100.0
    _dumpC = 0
    Autobots.Report._resetForTests()
end

---------------------------------------------------------------------------
-- 5. TESTS
---------------------------------------------------------------------------
print("\n=== [T1] Report priority selection ===")
do
    reset()
    local me = { 0, 0, 0 }
    Autobots.Report.PostReport("v1", 0.55, { 10, 0, 0 },  "scout", _now, "stuck",
                               { force = true })
    Autobots.Report.PostReport("v2", 0.15, { 50, 0, 0 },  "scout", _now, "critical",
                               { force = true })
    Autobots.Report.PostReport("v3", 0.02, { 100, 0, 0 }, "scout", _now, "destroyed",
                               { force = true })
    local best = pickBestReport(me)
    check("destroyed wins over critical+stuck",
          best and best.targetVehicleId == "v3",
          "got=" .. (best and best.targetVehicleId or "nil"))
end

do
    reset()
    local me = { 0, 0, 0 }
    Autobots.Report.PostReport("va", 0.55, { 5, 0, 0 },  "scout", _now, "stuck",
                               { force = true })
    Autobots.Report.PostReport("vb", 0.55, { 80, 0, 0 }, "scout", _now, "stuck",
                               { force = true })
    local best = pickBestReport(me)
    check("closer stuck wins over farther stuck",
          best and best.targetVehicleId == "va",
          "got=" .. (best and best.targetVehicleId or "nil"))
end

do
    reset()
    Autobots.Report.PostReport("vd", 0.80, { 5, 0, 0 }, "scout", _now, "damaged",
                               { force = true })
    local best = pickBestReport({0,0,0})
    check("damaged reports are ignored", best == nil,
          "got=" .. (best and best.targetVehicleId or "nil"))
end

print("\n=== [T2] Claim / expiry logic ===")
do
    reset()
    local ok1 = Autobots.Claim.Try("vX", "rm1", _now, 10)
    local ok2 = Autobots.Claim.Try("vX", "rm2", _now, 10)
    check("first claim succeeds", ok1 == true)
    check("second claim blocked while alive", ok2 == false)
    check("owner is rm1", Autobots.Claim.Owner("vX", _now) == "rm1")
    advance(11)
    check("claim expires after TTL", Autobots.Claim.Owner("vX", _now) == nil)
    local ok3 = Autobots.Claim.Try("vX", "rm2", _now, 10)
    check("re-claim succeeds after expiry", ok3 == true)
end

do
    reset()
    Autobots.Claim.Try("vY", "rm1", _now, 20)
    local renewed = Autobots.Claim.Renew("vY", "rm1", _now + 5, 20)
    check("renew by same owner succeeds", renewed == true)
    local renewedBad = Autobots.Claim.Renew("vY", "rm2", _now + 6, 20)
    check("renew by different owner fails", renewedBad == false)
    Autobots.Claim.Release("vY", "rm1")
    check("release clears owner", Autobots.Claim.Owner("vY", _now + 7) == nil)
end

print("\n=== [T3] Status -> action mapping ===")
do
    check("stuck -> liftAndMove",  ACTION_FOR_STATUS["stuck"]     == "liftAndMove")
    check("critical -> chainsaw",  ACTION_FOR_STATUS["critical"]  == "chainsaw")
    check("destroyed -> callDump", ACTION_FOR_STATUS["destroyed"] == "callDump")
    check("damaged -> nil",        ACTION_FOR_STATUS["damaged"]   == nil)
end

print("\n=== [T4] Escalation after failed lifts ===")
do
    reset()
    local vid = "vEsc"
    local fk = "level.autobots.liftFails." .. vid
    for i = 1, 3 do SetInt(fk, i) end
    check("lift fail counter persists", GetInt(fk) == 3)
    
    Autobots.Report.PostReport(vid, 0.40, { 1, 2, 3 }, "repairman", _now, "critical",
                               { force = true, reasons = "lift-failed" })
    
    local open = Autobots.Report.GetOpenReports()
    local found
    for _, r in ipairs(open) do
        if r.targetVehicleId == vid and r.status == "critical" then
            found = r; break
        end
    end
    
    check("escalated report exists with status=critical", found ~= nil)
    
    -- FIXED: Separate the logic to avoid multi-return value issues
    local hasReasons = false
    if found and found.reasons then
        local startPos = found.reasons:find("lift-failed", 1, true)
        hasReasons = (startPos ~= nil)
    end
    
    check("escalated report carries reasons", hasReasons,
          "reasons='" .. tostring(found and found.reasons) .. "'")
end

print("\n=== [T5] Dump Truck request format ===")
do
    reset()
    local id = postDump({ 10.5, 2.25, -7.8 }, "demolished", "r_123_1")
    local k = DUMP_PREFIX .. id
    check("dump key .position is set",
          GetString(k .. ".position") == "10.50,2.25,-7.80")
    check("dump key .time is set",
          math.abs(GetFloat(k .. ".time") - _now) < 1e-6)
    check("dump key .handled is false",
          GetBool(k .. ".handled") == false)
    check("dump key .reason is 'demolished'",
          GetString(k .. ".reason") == "demolished")
    check("dump key .sourceReportId is set",
          GetString(k .. ".sourceReportId") == "r_123_1")
    local idx = GetString(DUMP_INDEX) or ""
    local found = false
    for part in idx:gmatch("[^,]+") do
        if part == id then found = true; break end
    end
    check("dump index contains the new id", found)
end

---------------------------------------------------------------------------
-- 6. Summary
---------------------------------------------------------------------------
print(string.format("\n=== %d passed, %d failed ===", passed, failed))
os.exit(failed == 0 and 0 or 1)