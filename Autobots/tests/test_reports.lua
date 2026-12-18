--[[
    Standalone mock test for the AutoBots report system.
    Runs without Teardown by stubbing the registry functions.
]]

-- ---------- Registry mock ----------
local registry = {}

function SetString(k, v) registry[k] = { t = "s", v = tostring(v) } end
function GetString(k)
    local e = registry[k]
    return e and e.t == "s" and e.v or nil
end
function SetFloat(k, v) registry[k] = { t = "f", v = tonumber(v) or 0 } end
function GetFloat(k)
    local e = registry[k]
    return e and e.t == "f" and e.v or nil
end
function SetBool(k, v) registry[k] = { t = "b", v = not not v } end
function GetBool(k)
    local e = registry[k]
    return e and e.t == "b" and e.v or nil
end

-- ---------- Stub Teardown globals common.lua expects ----------
function GetTime() return _mockTime or 0 end

-- ---------- Load common.lua ----------
Autobots = {}
Autobots.Report = {}
local Report = Autobots.Report
Report.DEDUP_WINDOW = 60.0
Report.PREFIX       = "level.autobots.report."
Report.LAST_PREFIX  = "level.autobots.lastReport."
Report.INDEX_KEY    = "level.autobots.reportIndex"

local _reportCounter = 0
local function makeReportId()
    _reportCounter = _reportCounter + 1
    local t = GetTime()
    return string.format("r_%d_%d", math.floor(t * 1000), _reportCounter)
end
local function vec3ToString(x,y,z)
    return string.format("%.2f,%.2f,%.2f", x or 0, y or 0, z or 0)
end
local function stringToVec3(s)
    if not s then return 0,0,0 end
    local x,y,z = s:match("([^,]+),([^,]+),([^,]+)")
    return tonumber(x) or 0, tonumber(y) or 0, tonumber(z) or 0
end
function Report.classifyHealth(h)
    if h <= 0.05 then return "destroyed" end
    if h <= 0.25 then return "critical"  end
    if h <= 0.60 then return "damaged"   end
    return "stuck"
end

-- FIXED: Check if last exists before applying dedup
function Report.PostReport(vehicleId, health, position, reporter, now)
    if not vehicleId then return nil end
    local lastKey = Report.LAST_PREFIX .. tostring(vehicleId)
    local last = GetFloat(lastKey)  -- nil if never posted
    if last and (now - last < Report.DEDUP_WINDOW) then return nil end

    local id = makeReportId()
    local key = Report.PREFIX .. id
    local px,py,pz
    if type(position) == "table" then
        px,py,pz = position.x or 0, position.y or 0, position.z or 0
    else
        px,py,pz = position or 0, 0, 0
    end
    SetString(key .. ".targetVehicleId", tostring(vehicleId))
    SetFloat(key .. ".health",            health or 0)
    SetString(key .. ".status",           Report.classifyHealth(health))
    SetString(key .. ".position",         vec3ToString(px,py,pz))
    SetFloat(key .. ".time",              now)
    SetString(key .. ".reporter",         reporter or "drone")
    SetBool (key .. ".handled",           false)
    SetFloat(lastKey, now)

    local idx = GetString(Report.INDEX_KEY) or ""
    if idx == "" then idx = id else idx = idx .. "," .. id end
    SetString(Report.INDEX_KEY, idx)
    return id
end

function Report.GetOpenReports()
    local idx = GetString(Report.INDEX_KEY) or ""
    if idx == "" then return {} end
    local out = {}
    for id in idx:gmatch("[^,]+") do
        local key = Report.PREFIX .. id
        local handled = GetBool(key .. ".handled")
        if not handled then
            local px,py,pz = stringToVec3(GetString(key .. ".position"))
            table.insert(out, {
                id              = id,
                targetVehicleId = GetString(key .. ".targetVehicleId"),
                health          = GetFloat(key .. ".health"),
                status          = GetString(key .. ".status"),
                position        = { x = px, y = py, z = pz },
                time            = GetFloat(key .. ".time"),
                reporter        = GetString(key .. ".reporter"),
            })
        end
    end
    return out
end

function Report.MarkHandled(id)
    if not id then return end
    SetBool(Report.PREFIX .. id .. ".handled", true)
end

function Report._resetForTests()
    SetString(Report.INDEX_KEY, "")
    registry = {}
    _reportCounter = 0
end

-- ---------- Test harness ----------
local passed, failed = 0, 0
local function check(name, cond)
    if cond then
        passed = passed + 1
        print("  PASS  " .. name)
    else
        failed = failed + 1
        print("  FAIL  " .. name)
    end
end

print("-- Test 1: first post succeeds --")
Report._resetForTests()
_mockTime = 10.0
local id1 = Report.PostReport("v_42", 0.5, {x=1,y=2,z=3}, "drone", _mockTime)
check("returns an id", id1 ~= nil)
local open = Report.GetOpenReports()
check("one open report", #open == 1)
if #open > 0 then
    check("vehicle id stored", open[1].targetVehicleId == "v_42")
    check("health stored",     math.abs(open[1].health - 0.5) < 1e-6)
    check("status classified", open[1].status == "damaged")
    check("reporter stored",   open[1].reporter == "drone")
    check("position parsed",   open[1].position.x == 1 and open[1].position.z == 3)
end

print("-- Test 2: dedup within 60s blocks same vehicle --")
_mockTime = 15.0
local id2 = Report.PostReport("v_42", 0.4, {x=1,y=2,z=3}, "drone", _mockTime)
check("duplicate blocked", id2 == nil)
check("still one open report", #Report.GetOpenReports() == 1)

print("-- Test 3: different vehicle is NOT blocked --")
local id3 = Report.PostReport("v_99", 0.2, {x=5,y=6,z=7}, "scout", _mockTime)
check("different vehicle allowed", id3 ~= nil)
check("two open reports now", #Report.GetOpenReports() == 2)

print("-- Test 4: after 60s window, same vehicle can post again --")
_mockTime = 80.0
local id4 = Report.PostReport("v_42", 0.3, {x=1,y=2,z=3}, "drone", _mockTime)
check("post after window succeeds", id4 ~= nil)
check("three open reports", #Report.GetOpenReports() == 3)

print("-- Test 5: MarkHandled removes from open list --")
Report.MarkHandled(id1)
local openAfter = Report.GetOpenReports()
check("open count drops to 2", #openAfter == 2)
for _, r in ipairs(openAfter) do
    check("handled report not in open list", r.id ~= id1)
end

print("-- Test 6: health classification boundaries --")
check("0.04 -> destroyed", Report.classifyHealth(0.04) == "destroyed")
check("0.20 -> critical",  Report.classifyHealth(0.20) == "critical")
check("0.50 -> damaged",   Report.classifyHealth(0.50) == "damaged")
check("0.80 -> stuck",     Report.classifyHealth(0.80) == "stuck")

print()
print(string.format("Results: %d passed, %d failed", passed, failed))
os.exit(failed == 0 and 0 or 1)