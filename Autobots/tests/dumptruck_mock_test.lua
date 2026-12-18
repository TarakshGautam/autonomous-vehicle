--[[
    tests/dumptruck_mock_test.lua

    Plain Lua 5.1 mock test for AutoBots Dump Truck logic.
    No Teardown APIs are required.

    Covers:
      - dump request format compatibility with Repair Man
      - open request listing
      - priority selection: oldest first, then nearest
      - claim/expiry logic
      - load cap logic
      - dump spot validation scoring
]]

---------------------------------------------------------------------------
-- MINIMAL MOCK REGISTRY
---------------------------------------------------------------------------
local reg = {}

local function ResetRegistry()
    reg = {}
end

local function GetString(k)
    local v = reg[k]
    if v == nil then return "" end
    if type(v) == "string" then return v end
    return tostring(v)
end

local function SetString(k, v)
    reg[k] = tostring(v or "")
end

local function GetFloat(k)
    return tonumber(reg[k]) or 0
end

local function SetFloat(k, v)
    reg[k] = tonumber(v) or 0
end

local function GetInt(k)
    return math.floor(tonumber(reg[k]) or 0)
end

local function SetInt(k, v)
    reg[k] = math.floor(tonumber(v) or 0)
end

local function GetBool(k)
    local v = reg[k]
    if v == nil then return false end
    if type(v) == "boolean" then return v end
    return v == "true" or v == 1 or v == "1"
end

local function SetBool(k, v)
    reg[k] = v and true or false
end

local function HasKey(k)
    return reg[k] ~= nil
end

local function ClearKey(prefix)
    for k, _ in pairs(reg) do
        if k:sub(1, #prefix) == prefix then
            reg[k] = nil
        end
    end
end

local function ListKeys(prefix)
    local out = {}
    for k, _ in pairs(reg) do
        if k:sub(1, #prefix) == prefix then
            out[#out + 1] = k
        end
    end
    return out
end

---------------------------------------------------------------------------
-- VECTOR HELPERS
---------------------------------------------------------------------------
local function Vec3ToString(p)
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

local function ParseVec3(s)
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

local function distXZ(a, b)
    local ax = a.x or a[1] or 0
    local az = a.z or a[3] or 0
    local bx = b.x or b[1] or 0
    local bz = b.z or b[3] or 0
    local dx = ax - bx
    local dz = az - bz
    return math.sqrt(dx * dx + dz * dz)
end

---------------------------------------------------------------------------
-- MOCK REPAIR MAN DUMP REQUEST WRITER
---------------------------------------------------------------------------
local DUMP_PREFIX = "level.autobots.dump."
local DUMP_INDEX_KEY = "level.autobots.dumpIndex"
local DUMP_COUNTER_KEY = "level.autobots.dumpCounter"

local function makeDumpId(now)
    local n = GetInt(DUMP_COUNTER_KEY) + 1
    SetInt(DUMP_COUNTER_KEY, n)
    return string.format("d_%d_%d", math.floor((now or 0) * 1000), n)
end

local function PostDumpRequest(position, reason, sourceReportId, now)
    now = now or 0
    local id = makeDumpId(now)
    local key = DUMP_PREFIX .. id

    SetString(key .. ".position", Vec3ToString(position))
    SetFloat(key .. ".time", now)
    SetBool(key .. ".handled", false)
    SetString(key .. ".reason", reason or "demolished")
    SetString(key .. ".sourceReportId", sourceReportId or "")

    local idx = GetString(DUMP_INDEX_KEY)
    if idx == "" then
        idx = id
    else
        idx = idx .. "," .. id
    end
    SetString(DUMP_INDEX_KEY, idx)

    return id
end

---------------------------------------------------------------------------
-- MOCK DUMP REQUEST LISTING
---------------------------------------------------------------------------
local DUMP_MAX_AGE = 900.0
local DUMP_MAX_FUTURE_SKEW = 120.0

local function collectDumpIds()
    local seen, ids = {}, {}

    for _, k in ipairs(ListKeys("level.autobots.dump") or {}) do
        local id = k
        if id:sub(1, #DUMP_PREFIX) == DUMP_PREFIX then
            id = id:sub(#DUMP_PREFIX + 1)
        end
        id = id:match("^[^.]+")
        if id and not seen[id] then
            seen[id] = true
            ids[#ids + 1] = id
        end
    end

    for id in GetString(DUMP_INDEX_KEY):gmatch("[^,]+") do
        if not seen[id] then
            seen[id] = true
            ids[#ids + 1] = id
        end
    end

    return ids
end

local function ListOpenDumpRequests(now, maxAge)
    now = now or 0
    maxAge = maxAge or DUMP_MAX_AGE

    local out = {}

    for _, id in ipairs(collectDumpIds()) do
        local key = DUMP_PREFIX .. id

        if HasKey(key .. ".time") and not GetBool(key .. ".handled") then
            local t = GetFloat(key .. ".time")
            local stale =
                (t > now + DUMP_MAX_FUTURE_SKEW) or
                ((now - t) > maxAge)

            if not stale then
                local pos = ParseVec3(GetString(key .. ".position"))

                -- Repair Man compatibility fallback.
                if pos.x == 0 and pos.y == 0 and pos.z == 0 then
                    local src = GetString(key .. ".sourceReportId")
                    if src ~= "" then
                        local reportPos = ParseVec3(
                            GetString("level.autobots.report." .. src .. ".position")
                        )
                        if reportPos.x ~= 0 or reportPos.y ~= 0 or reportPos.z ~= 0 then
                            pos = reportPos
                        end
                    end
                end

                out[#out + 1] = {
                    id = id,
                    position = pos,
                    time = t,
                    reason = GetString(key .. ".reason"),
                    sourceReportId = GetString(key .. ".sourceReportId"),
                }
            end
        end
    end

    return out
end

---------------------------------------------------------------------------
-- MOCK CLAIM SYSTEM
---------------------------------------------------------------------------
local CLAIM_PREFIX = "level.autobots.claim."
local CLAIM_MAX_TTL_SKEW = 120.0

local function claimAlive(id, now)
    local k = CLAIM_PREFIX .. tostring(id)
    local exp = GetFloat(k .. ".expires")

    if exp <= now then return false end
    if exp > now + CLAIM_MAX_TTL_SKEW then return false end

    return true
end

local function ClaimTry(id, owner, now, ttl)
    local k = CLAIM_PREFIX .. tostring(id)
    local cur = GetString(k .. ".owner")

    if cur ~= "" and cur ~= owner and claimAlive(id, now) then
        return false
    end

    SetString(k .. ".owner", owner)
    SetFloat(k .. ".expires", now + (ttl or 45))
    return true
end

local function ClaimRenew(id, owner, now, ttl)
    local k = CLAIM_PREFIX .. tostring(id)
    if GetString(k .. ".owner") ~= owner then return false end
    SetFloat(k .. ".expires", now + (ttl or 45))
    return true
end

local function ClaimRelease(id, owner)
    local k = CLAIM_PREFIX .. tostring(id)
    if owner and GetString(k .. ".owner") ~= owner then return end
    reg[k .. ".owner"] = nil
    reg[k .. ".expires"] = nil
end

local function ClaimOwner(id, now)
    local k = CLAIM_PREFIX .. tostring(id)
    if not claimAlive(id, now) then return nil end
    local o = GetString(k .. ".owner")
    if o == "" then return nil end
    return o
end

---------------------------------------------------------------------------
-- PRIORITY SELECTION
---------------------------------------------------------------------------
local function SelectBestRequest(requests, truckPos, now)
    local best, bestScore = nil, nil

    for _, r in ipairs(requests) do
        local d = distXZ(truckPos, r.position)
        local age = now - (r.time or 0)
        if age < 0 then age = 0 end

        -- Oldest first, then nearest.
        local score = age * 10000 - d

        if not bestScore or score > bestScore then
            best = r
            bestScore = score
        end
    end

    return best
end

---------------------------------------------------------------------------
-- LOAD CAP LOGIC
---------------------------------------------------------------------------
local function ApplyLoadCap(bodies, maxBodies, maxTotalMass, maxBodyMass)
    local sorted = {}
    for _, b in ipairs(bodies) do
        sorted[#sorted + 1] = b
    end

    table.sort(sorted, function(a, b)
        return a.mass > b.mass
    end)

    local accepted = {}
    local total = 0

    for _, item in ipairs(sorted) do
        if #accepted >= maxBodies then
            break
        end

        if item.mass <= maxBodyMass and total + item.mass <= maxTotalMass then
            accepted[#accepted + 1] = item
            total = total + item.mass
        end
    end

    local remaining = #sorted - #accepted
    return accepted, total, remaining
end

---------------------------------------------------------------------------
-- DUMP SPOT VALIDATION SCORING
---------------------------------------------------------------------------
local function ScoreDumpSpot(params)
    params = params or {}

    local reachable       = params.reachable or false
    local groundOk        = params.groundOk or false
    local flatDiff        = params.flatDiff or 99
    local clearHits       = params.clearHits or 0
    local nearbyVehicles  = params.nearbyVehicles or 0
    local playerDist      = params.playerDist or 999
    local distFromRequest = params.distFromRequest or 0
    local usedDist        = params.usedDist or 999

    local minDist = params.minDist or 80
    local maxDist = params.maxDist or 200
    local maxGroundDiff = params.maxGroundDiff or 0.8
    local spotPlayerDist = params.spotPlayerDist or 20

    local valid =
        reachable and
        groundOk and
        flatDiff <= maxGroundDiff and
        clearHits == 0 and
        nearbyVehicles == 0 and
        playerDist >= spotPlayerDist and
        distFromRequest >= minDist * 0.75 and
        distFromRequest <= maxDist * 1.25

    local score = 0

    if reachable then score = score + 30 else score = score - 50 end
    if groundOk then score = score + 20 - flatDiff * 10 else score = score - 40 end

    score = score - clearHits * 5
    score = score - nearbyVehicles * 20

    if playerDist < spotPlayerDist then
        score = score - (spotPlayerDist - playerDist) * 2
    end

    local ideal = (minDist + maxDist) * 0.5
    score = score - math.abs(distFromRequest - ideal) / 5

    if usedDist < 40 then
        score = score + (40 - usedDist) * 0.5
    end

    return valid, score
end

---------------------------------------------------------------------------
-- ASSERT HELPERS
---------------------------------------------------------------------------
local failures = 0

local function check(cond, msg)
    if cond then
        print("PASS: " .. msg)
    else
        failures = failures + 1
        print("FAIL: " .. msg)
    end
end

local function almost(a, b, eps)
    eps = eps or 0.01
    return math.abs(a - b) < eps
end

---------------------------------------------------------------------------
-- TEST 1: REQUEST FORMAT COMPATIBILITY
---------------------------------------------------------------------------
print("\n--- Test 1: dump request format compatibility ---")
ResetRegistry()

local idNamed = PostDumpRequest(
    { x = 10.5, y = 1.25, z = -3.75 },
    "demolished",
    "r_source_1",
    100.0
)

local idArray = PostDumpRequest(
    { 20.0, 0.0, 30.0 },
    "destroyed",
    "",
    110.0
)

check(
    GetString(DUMP_PREFIX .. idNamed .. ".position") == "10.50,1.25,-3.75",
    "named-table position serializes correctly"
)

check(
    GetString(DUMP_PREFIX .. idArray .. ".position") == "20.00,0.00,30.00",
    "array position serializes correctly"
)

check(
    GetBool(DUMP_PREFIX .. idNamed .. ".handled") == false,
    "new request starts unhandled"
)

check(
    GetString(DUMP_PREFIX .. idNamed .. ".reason") == "demolished",
    "reason stored"
)

check(
    GetString(DUMP_PREFIX .. idNamed .. ".sourceReportId") == "r_source_1",
    "sourceReportId stored"
)

local open = ListOpenDumpRequests(120.0, 900.0)
check(#open == 2, "two open requests listed")

---------------------------------------------------------------------------
-- TEST 2: ZERO POSITION FALLBACK TO SOURCE REPORT
---------------------------------------------------------------------------
print("\n--- Test 2: zero-position fallback to source report ---")
ResetRegistry()

SetString(
    "level.autobots.report.r_broken.position",
    "44.00,2.00,55.00"
)

local idZero = PostDumpRequest(
    { x = 0, y = 0, z = 0 },
    "destroyed",
    "r_broken",
    50.0
)

local open2 = ListOpenDumpRequests(60.0, 900.0)
check(#open2 == 1, "one open request after zero-position post")
check(
    almost(open2[1].position.x, 44.0) and
    almost(open2[1].position.y, 2.0) and
    almost(open2[1].position.z, 55.0),
    "zero position falls back to source report position"
)

---------------------------------------------------------------------------
-- TEST 3: PRIORITY SELECTION — OLDEST FIRST, THEN NEAREST
---------------------------------------------------------------------------
print("\n--- Test 3: request priority selection ---")
ResetRegistry()

local now = 1000.0

local oldFar = PostDumpRequest(
    { x = 100, y = 0, z = 0 },
    "demolished",
    "",
    now - 500
)

local newNear = PostDumpRequest(
    { x = 10, y = 0, z = 0 },
    "destroyed",
    "",
    now - 10
)

local truck = { x = 0, y = 0, z = 0 }
local reqs = ListOpenDumpRequests(now, 900.0)
local best = SelectBestRequest(reqs, truck, now)

check(best and best.id == oldFar, "older request wins even if farther")

-- Same age, nearest should win.
ResetRegistry()
local a = PostDumpRequest({ x = 50, y = 0, z = 0 }, "demolished", "", now - 100)
local b = PostDumpRequest({ x = 10, y = 0, z = 0 }, "destroyed", "", now - 100)

reqs = ListOpenDumpRequests(now, 900.0)
best = SelectBestRequest(reqs, truck, now)

check(best and best.id == b, "same-age request selects nearest")

---------------------------------------------------------------------------
-- TEST 4: CLAIM / EXPIRY / MULTI-TRUCK SAFETY
---------------------------------------------------------------------------
print("\n--- Test 4: claim and expiry logic ---")
ResetRegistry()

local jobId = "d_test_claim"
local t0 = 100.0

check(ClaimTry(jobId, "truckA", t0, 30) == true, "truckA claims free job")
check(ClaimOwner(jobId, t0 + 1) == "truckA", "owner is truckA")
check(ClaimTry(jobId, "truckB", t0 + 1, 30) == false, "truckB cannot steal live claim")

check(ClaimRenew(jobId, "truckA", t0 + 20, 30) == true, "truckA can renew")
check(ClaimRenew(jobId, "truckB", t0 + 20, 30) == false, "truckB cannot renew foreign claim")

-- After expiry, truckB can claim.
check(ClaimTry(jobId, "truckB", t0 + 60, 30) == true, "truckB claims after expiry")

-- Future skew protection: an absurd future expiry is treated stale.
SetFloat(CLAIM_PREFIX .. "skew.expires", 10000.0)
SetString(CLAIM_PREFIX .. "skew.owner", "ghost")
check(ClaimOwner("skew", 100.0) == nil, "future-skewed claim is ignored")

---------------------------------------------------------------------------
-- TEST 5: LOAD CAP LOGIC
---------------------------------------------------------------------------
print("\n--- Test 5: load cap logic ---")

local bodies = {
    { name = "huge",  mass = 6000 },
    { name = "big1",  mass = 5000 },
    { name = "big2",  mass = 4000 },
    { name = "med",   mass = 1000 },
    { name = "small", mass = 200 },
}

-----------------------------------------------------------------------
-- 5A: Total mass cap
--
-- maxTotalMass = 6000 means:
--   huge  6000 is skipped because maxBodyMass = 5000
--   big1  5000 accepted
--   big2  4000 skipped because 5000 + 4000 > 6000
--   med   1000 accepted because 5000 + 1000 = 6000
--   small  200 skipped because 6000 + 200 > 6000
-----------------------------------------------------------------------
local accepted, total, remaining =
    ApplyLoadCap(bodies, 3, 6000, 5000)

check(#accepted == 2, "load cap accepts exactly 2 bodies")
check(accepted[1].name == "big1", "largest acceptable body first")
check(accepted[2].name == "med", "smaller body fits after skipping over-cap body")
check(total == 6000, "total mass is 6000")
check(remaining == 3, "remaining count is correct")

-----------------------------------------------------------------------
-- 5B: Body count cap
--
-- maxBodies = 2 means:
--   huge  6000 skipped because maxBodyMass = 5000
--   big1  5000 accepted
--   big2  4000 accepted
--   stop because maxBodies reached
-----------------------------------------------------------------------
local accepted2, total2, remaining2 =
    ApplyLoadCap(bodies, 2, 10000, 5000)

check(#accepted2 == 2, "body count cap accepts exactly 2 bodies")
check(accepted2[1].name == "big1", "body count cap keeps largest acceptable first")
check(accepted2[2].name == "big2", "body count cap keeps second largest acceptable")
check(total2 == 9000, "body count cap total mass is 9000")
check(remaining2 == 3, "body count cap remaining count is correct")

---------------------------------------------------------------------------
-- TEST 6: DUMP SPOT VALIDATION SCORING
---------------------------------------------------------------------------
print("\n--- Test 6: dump spot validation scoring ---")

local good = {
    reachable = true,
    groundOk = true,
    flatDiff = 0.2,
    clearHits = 0,
    nearbyVehicles = 0,
    playerDist = 35,
    distFromRequest = 120,
    usedDist = 999,
}

local badUnreachable = {
    reachable = false,
    groundOk = true,
    flatDiff = 0.2,
    clearHits = 0,
    nearbyVehicles = 0,
    playerDist = 35,
    distFromRequest = 120,
    usedDist = 999,
}

local badPlayer = {
    reachable = true,
    groundOk = true,
    flatDiff = 0.2,
    clearHits = 0,
    nearbyVehicles = 0,
    playerDist = 5,
    distFromRequest = 120,
    usedDist = 999,
}

local nearOldPile = {
    reachable = true,
    groundOk = true,
    flatDiff = 0.3,
    clearHits = 0,
    nearbyVehicles = 0,
    playerDist = 35,
    distFromRequest = 110,
    usedDist = 10,
}

local vGood, sGood = ScoreDumpSpot(good)
local vBad1, sBad1 = ScoreDumpSpot(badUnreachable)
local vBad2, sBad2 = ScoreDumpSpot(badPlayer)
local vPile, sPile = ScoreDumpSpot(nearOldPile)

check(vGood == true, "good spot validates")
check(vBad1 == false, "unreachable spot rejects")
check(vBad2 == false, "player-too-close spot rejects")
check(vPile == true, "near-old-pile spot validates")
check(sPile > sGood, "near-old-pile scores higher due dump pile bias")

---------------------------------------------------------------------------
-- SUMMARY
---------------------------------------------------------------------------
print("\n----------------------------------------")
if failures == 0 then
    print("ALL MOCK TESTS PASSED")
else
    print(string.format("%d MOCK TEST(S) FAILED", failures))
end