--[[ AutoBots - Scout logic mock tests (classification + claims + supersede).
     Stubs mimic REAL Teardown registry defaults: GetString->"" , GetFloat->0,
     GetBool->false for missing keys (this is what broke the old dedup). ]]

local registry = {}
function SetString(k, v) registry[k] = tostring(v) end
function GetString(k) local v = registry[k]; return v ~= nil and tostring(v) or "" end
function SetFloat(k, v) registry[k] = tonumber(v) or 0 end
function GetFloat(k) local v = registry[k]; return v ~= nil and tonumber(v) or 0 end
function SetBool(k, v) registry[k] = not not v end
function GetBool(k) return registry[k] == true end
function SetInt(k, v) registry[k] = math.floor(tonumber(v) or 0) end
function GetInt(k) return math.floor(tonumber(registry[k]) or 0) end
function HasKey(k) return registry[k] ~= nil end
function ClearKey(k)
    registry[k] = nil
    local p = k .. "."
    for key in pairs(registry) do
        if key:sub(1, #p) == p then registry[key] = nil end
    end
end
function ListKeys(parent)
    local p, seen, out = parent .. ".", {}, {}
    for k in pairs(registry) do
        if k:sub(1, #p) == p then
            local child = k:sub(#p + 1):match("^[^.]+")
            if child and not seen[child] then seen[child] = true; out[#out+1] = child end
        end
    end
    return out
end
function GetTime() return _G._mockTime or 0 end

-- Load the REAL shared library (pure Lua at file scope).
local loaded = false
for _, p in ipairs({ "mods/AutoBots/lib/common.lua", "../lib/common.lua",
                     "lib/common.lua", "common.lua" }) do
    local f = io.open(p, "r")
    if f then f:close(); dofile(p); loaded = true; break end
end
assert(loaded, "common.lua not found - run from repo root or mod root")

local passed, failed = 0, 0
local function check(name, cond)
    if cond then passed = passed + 1; print("  PASS  " .. name)
    else failed = failed + 1; print("  FAIL  " .. name) end
end
local function has(list, s)
    for _, v in ipairs(list or {}) do if v == s then return true end end
    return false
end
local function samples(t)
    t = t or {}
    return { valid = t.valid ~= false, healthStart = t.healthStart or t.healthEnd or 1,
             healthEnd = t.healthEnd or 1, count = t.count or 10,
             stillCount = t.stillCount or 0, flippedCount = t.flippedCount or 0,
             wedgedCount = t.wedgedCount or 0, airCount = t.airCount or 0,
             playerThrottleNoMoveCount = t.playerThrottleNoMoveCount or 0 }
end

print("-- Classification --")
local C = Autobots.ClassifyDiagnosis
check("invalid target -> destroyed",  C(samples{valid=false, healthEnd=0.5}) == "destroyed")
check("h=0.02 -> destroyed",          C(samples{healthEnd=0.02}) == "destroyed")
check("h=0.15 -> critical",           C(samples{healthEnd=0.15}) == "critical")
check("h=0.20 boundary -> critical",  C(samples{healthEnd=0.20}) == "critical")
check("h=0.50 plain -> damaged",      C(samples{healthEnd=0.50}) == "damaged")
check("h=0.985 -> damaged",           C(samples{healthEnd=0.985}) == "damaged")
check("h=0.90 flipped -> stuck",      C(samples{healthEnd=0.90, flippedCount=8}) == "stuck")
check("h=0.50 wedged+still -> stuck", C(samples{healthEnd=0.50, wedgedCount=6, stillCount=9}) == "stuck")
check("wedged but moving -> damaged", C(samples{healthEnd=0.50, wedgedCount=6, stillCount=2}) == "damaged")
check("wheels off ground -> stuck",   C(samples{healthEnd=0.70, airCount=6, stillCount=9}) == "stuck")
check("throttle-no-move -> stuck",    C(samples{healthEnd=0.70, playerThrottleNoMoveCount=3}) == "stuck")
check("h=0.10 flipped -> critical (precedence)", C(samples{healthEnd=0.10, flippedCount=8}) == "critical")
local st, reasons = C(samples{healthEnd=0.10, flippedCount=8})
check("critical keeps 'flipped' reason", has(reasons, "flipped"))
st, reasons = C(samples{healthEnd=0.90, flippedCount=8})
check("stuck has 'flipped' reason", has(reasons, "flipped"))
st = C(samples{healthStart=0.8, healthEnd=0.5})
check("worsening still damaged", st == "damaged")
check("h=0.999 -> nil (recovered)", C(samples{healthEnd=0.999}) == nil)

print("-- Claims --")
local Claim = Autobots.Claim
_mockTime = 100
check("A claims v1",            Claim.Try("v1", "A", 100, 45) == true)
check("B blocked on v1",        Claim.Try("v1", "B", 101, 45) == false)
check("A re-claims own v1",     Claim.Try("v1", "A", 102, 45) == true)
check("owner is A",             Claim.Owner("v1", 103) == "A")
check("B claims other v2",      Claim.Try("v2", "B", 103, 45) == true)
check("A renew works",          Claim.Renew("v1", "A", 140, 45) == true)
check("B renew fails",          Claim.Renew("v1", "B", 140, 45) == false)
check("expired at 186",         Claim.Owner("v1", 186) == nil)
check("B takes expired v1",     Claim.Try("v1", "B", 186, 45) == true)
check("A renew fails after loss", Claim.Renew("v1", "A", 187, 45) == false)
Claim.Release("v1", "B")
check("released -> no owner",   Claim.Owner("v1", 187) == nil)
check("A claims after release", Claim.Try("v1", "A", 188, 45) == true)

print("-- Report supersede + dedup regression --")
_mockTime = 10  -- early game time: the OLD dedup bug blocked first posts here
local droneId = Autobots.Report.PostReport("v77", 0.5, {x=1,y=2,z=3}, "drone", 10)
check("first drone post at t=10 works (regression)", droneId ~= nil)
local scoutId = Autobots.Report.PostScoutReport("v77", 0.45, {x=1,y=2,z=3},
                                                "stuck", {"flipped"}, 15)
check("scout supersedes within dedup window", scoutId ~= nil)
local open = Autobots.Report.GetOpenReports()
check("exactly one open report for v77", #open == 1)
if #open == 1 then
    check("open report is scout's",   open[1].id == scoutId)
    check("explicit status kept",     open[1].status == "stuck")
    check("scoutVerified flag",       open[1].scoutVerified == true)
    check("reasons stored",           open[1].reasons == "flipped")
end
check("drone re-post blocked by dedup",
      Autobots.Report.PostReport("v77", 0.45, {x=1,y=2,z=3}, "drone", 20) == nil)
check("lastHealth stored for worse-check",
      math.abs(GetFloat("level.autobots.lastHealth.v77") - 0.45) < 1e-6)
check("drone post after 60s allowed",
      Autobots.Report.PostReport("v77", 0.4, {x=1,y=2,z=3}, "drone", 80) ~= nil)

print()
print(string.format("Results: %d passed, %d failed", passed, failed))
os.exit(failed == 0 and 0 or 1)