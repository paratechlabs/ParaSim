---------------------------------------------------------------------
-- PARASIM - fly an FPV drone through a standing building
-- EdgeTX One-Time (Tools) script for 128x64 monochrome radios
-- Target: RadioMaster Pocket
--
-- Install as:  /SCRIPTS/TOOLS/PARASIM.lua   (SD card)
-- Start from:  SYS key -> Tools -> PARASIM
--
-- Controls (radio set to Mode 2, the EdgeTX default for most FPV pilots):
--   LEFT  stick up/down    = throttle (centre = hover, up = climb)
--   LEFT  stick left/right = yaw
--   RIGHT stick up/down    = pitch (forward / back)
--   RIGHT stick left/right = roll (slide left / right)
--   ENTER = start / retry     EXIT = menu (EXIT on menu = quit)
--   Menu: RIGHT stick up/down moves the cursor, left/right changes the MODE
--     (ANGLE / ACRO) or the GAME (CHALLENGE / FREESTYLE), or opens RATES
--     ANGLE = self-levelling, sticks set the tilt (easy)
--     ACRO  = sticks set the rotation rate, no self-levelling (real FPV)
--     FREESTYLE = no timer and no game over, bumps just bounce you back
--   In flight: ENTER switches between the FPV and the CHASE camera
--   RATES screen: RIGHT stick up/down picks a row, left/right changes it
--     (hold to repeat). ENTER or EXIT saves to /SCRIPTS/PARASIM.cfg and goes back.
--     Roll/pitch/yaw RATE = degrees per second at full stick, EXPO = softness
--     around centre, ANGLE TILT = maximum lean in angle mode.
--
-- Goal: fly through the steel/concrete box grid and reach the marker
-- cross before the timer runs out. Touching a beam, column or slab
-- panel ends the run.
--
-- API used (all checked against luadoc.edgetx.org / the working Pong
-- reference): lcd.clear, lcd.drawLine(x1,y1,x2,y2,pattern,flags),
-- lcd.drawFilledRectangle, lcd.drawRectangle, lcd.drawText,
-- lcd.drawNumber, lcd.refresh, getValue, getTime, LCD_W, LCD_H,
-- io.open/io.read/io.write/io.close (rates file), string.gmatch.
---------------------------------------------------------------------

-- screen ------------------------------------------------------------
local W  = LCD_W or 128
local H  = LCD_H or 64
local CX = math.floor(W / 2)
local CY = math.floor(H / 2)
local FOCAL = 58          -- projection scale (about 95 deg field of view)

-- constants (a missing constant becomes 0, never nil) ----------------
local FORCE_F = FORCE or 0
local ERASE_F = ERASE or 0
local SOLID_P = SOLID or 0
local DOT_P   = DOTTED or SOLID_P
local SML     = SMLSIZE or 0
local MID     = MIDSIZE or 0

-- events (a missing constant stays nil, comparisons are then false) --
local EV_ENTER_A = EVT_VIRTUAL_ENTER
local EV_ENTER_B = EVT_ENTER_BREAK
local EV_EXIT_A  = EVT_EXIT_BREAK
local EV_EXIT_B  = EVT_VIRTUAL_EXIT
local EV_NEXT    = EVT_VIRTUAL_NEXT
local EV_PREV    = EVT_VIRTUAL_PREV
local EV_INC     = EVT_VIRTUAL_INC
local EV_DEC     = EVT_VIRTUAL_DEC

local floor  = math.floor
local random = math.random
local sin    = math.sin
local cos    = math.cos
local abs    = math.abs
local sqrt   = math.sqrt

-- building ----------------------------------------------------------
local NX, NY, NK = 3, 3, 3   -- boxes in x, y and height
local S   = 36               -- box size (world units)
local BT  = 1.5              -- beam half thickness
local R   = 4                -- drone collision radius
local T   = BT + R           -- beam collision distance
local PT  = 5                -- slab panel collision distance
local NEAR = 2               -- camera near plane
local DRAW_FAR = 320         -- members farther than this are not drawn
local PANEL_P  = 0.35        -- chance that a floor cell is a closed slab

-- flight model --------------------------------------------------------
local TILT_REF = 0.35        -- tilt (radians) that gives the base sideways acceleration
local ACC      = 55          -- sideways acceleration at full tilt
local DRAG     = 1.3
local VZ_MAX   = 30          -- climb rate at full throttle
local CAM_UP   = 0.10        -- camera tilted up this much
local HOVER_DEAD = 0.10      -- throttle dead band around centre

-- acro mode (stick = rotation rate, thrust follows the tilt)
local PI        = 3.14159265
local ACRO_G    = 40         -- gravity (and hover thrust)
local ACRO_THR  = 0.8        -- throttle authority around hover
local ACRO_DRAG = 0.9
local COLLECT_R  = 11
local TIME0      = 45        -- seconds for the first marker
local TIME_MIN   = 20

local ST_TITLE = 0
local ST_PLAY  = 1
local ST_OVER  = 2
local ST_RATES = 3
local ST_CAMERA = 4

-- state -------------------------------------------------------------
local state   = ST_TITLE
local stateT  = 0
local lastT   = 0
local score   = 0
local best    = 0
local reason  = 0            -- 1 crash, 2 time up
local tleft   = TIME0
local x, y, z = 0, 0, 0
local vx, vy, vz = 0, 0, 0
local yaw, rollA, pitA = 0, 0, 0
local tx, ty, tz = 0, 0, 0
local invertP = false

-- adjustable rates (edited on the RATES screen, saved on the SD card)
local DEG = 3.14159265 / 180
local RT_N = 7
local rt       = { 260, 40, 260, 40, 140, 40, 20 }   -- current values
local RT_DEF   = { 260, 40, 260, 40, 140, 40, 20 }
local RT_MIN   = { 100,  0, 100,  0,  50,  0, 10 }
local RT_MAX   = { 1000, 100, 1000, 100, 600, 100, 45 }
local RT_STEP  = { 10, 5, 10, 5, 10, 5, 1 }
local RT_LABEL = { "ROLL RATE", "ROLL EXPO", "PITCH RATE", "PITCH EXPO",
                   "YAW RATE", "YAW EXPO", "ANGLE TILT", "RESET ALL" }
local CFG_FILE = "/SCRIPTS/PARASIM.cfg"
local menuSel = 1             -- title menu row: 1 MODE, 2 GAME, 3 RATES, 4 CAMERA
local rateSel = 1             -- row on the RATES screen
local navV = { dir = 0, t = 0, t0 = 0 }   -- stick "button" state, up/down
local navH = { dir = 0, t = 0, t0 = 0 }   -- stick "button" state, left/right
local flightMode = 0    -- 0 = ANGLE (self-levelling), 1 = ACRO
local gameType = 0      -- 0 = CHALLENGE, 1 = FREESTYLE (no timer, bumps bounce)
local camMode = 0       -- 0 = FPV camera, 1 = CHASE camera (ENTER in flight)
local CH_D = 42         -- adjustable chase camera distance behind the drone
local CH_H = 20         -- adjustable chase camera height above the drone
local CH_PITCH = 0.45   -- adjustable chase camera look-down angle
local camSel = 1

-- camera (set once per frame)
local cpx, cpy, cpz = 0, 0, 0
local rx, ry = 1, 0
local fx, fy, fz = 0, 1, 0
local ux, uy, uz = 0, 0, 1
local cr, sr = 1, 0

-- geometry tables (built once, reused every frame) ---------------------
local NV = (NX + 1) * (NY + 1) * (NK + 1)
local vwx, vwy, vwz = {}, {}, {}
local vcx, vcy, vcz = {}, {}, {}
local ma, mb = {}, {}
local NM = 0
local pan = {}

local function vid(i, j, k)
  return (k * (NY + 1) + j) * (NX + 1) + i + 1
end

for k = 0, NK do
  for j = 0, NY do
    for i = 0, NX do
      local n = vid(i, j, k)
      vwx[n] = i * S
      vwy[n] = j * S
      vwz[n] = k * S
      vcx[n] = 0
      vcy[n] = 0
      vcz[n] = 0
    end
  end
end

local function addMember(a, b)
  NM = NM + 1
  ma[NM] = a
  mb[NM] = b
end

for k = 0, NK do
  for j = 0, NY do
    for i = 0, NX do
      if i < NX then addMember(vid(i, j, k), vid(i + 1, j, k)) end
      if j < NY then addMember(vid(i, j, k), vid(i, j + 1, k)) end
      if k < NK then addMember(vid(i, j, k), vid(i, j, k + 1)) end
    end
  end
end

for n = 1, NK * NX * NY do pan[n] = false end

local function pid(i, j, k)
  return ((k - 1) * NY + j) * NX + i + 1
end

-- helpers -----------------------------------------------------------
local function rnd(v)
  return floor(v + 0.5)
end

local function rrange(a, b)
  a = floor(a)
  b = floor(b)
  if b <= a then return a end
  return random(a, b)
end

local function isKey(e, a, b)
  if (not e) or e == 0 then return false end
  return e == a or e == b
end

local function clampi(v, lo, hi)
  if v < lo then return lo end
  if v > hi then return hi end
  return v
end

-- clipped filled rectangle -------------------------------------------
local function fillBox(bx, by, bw, bh, flags)
  bx = floor(bx); by = floor(by)
  local x2 = bx + floor(bw) - 1
  local y2 = by + floor(bh) - 1
  if bx < 0 then bx = 0 end
  if by < 0 then by = 0 end
  if x2 > W - 1 then x2 = W - 1 end
  if y2 > H - 1 then y2 = H - 1 end
  if x2 < bx or y2 < by then return end
  lcd.drawFilledRectangle(bx, by, x2 - bx + 1, y2 - by + 1, flags)
end

-- clipped line (Liang-Barsky); lcd.drawLine() skips any line that touches
-- a coordinate outside the LCD, so every line is clipped first.
local ct0 = 0
local ct1 = 1
local function clipT(p, q)
  if p == 0 then return q >= 0 end
  local r = q / p
  if p < 0 then
    if r > ct1 then return false end
    if r > ct0 then ct0 = r end
  else
    if r < ct0 then return false end
    if r < ct1 then ct1 = r end
  end
  return true
end

local function line(x1, y1, x2, y2, pat)
  local dx = x2 - x1
  local dy = y2 - y1
  ct0 = 0
  ct1 = 1
  if clipT(-dx, x1) and clipT(dx, (W - 1) - x1)
     and clipT(-dy, y1) and clipT(dy, (H - 1) - y1) then
    local ax = clampi(rnd(x1 + ct0 * dx), 0, W - 1)
    local ay = clampi(rnd(y1 + ct0 * dy), 0, H - 1)
    local bx = clampi(rnd(x1 + ct1 * dx), 0, W - 1)
    local by = clampi(rnd(y1 + ct1 * dy), 0, H - 1)
    lcd.drawLine(ax, ay, bx, by, pat, FORCE_F)
  end
end

-- 3D camera -----------------------------------------------------------
local function setCam(px, py, pz, yw, pt, rl)
  cpx = px; cpy = py; cpz = pz
  local sy_ = sin(yw)
  local cy_ = cos(yw)
  local st = sin(pt)
  local ct = cos(pt)
  rx = cy_;       ry = -sy_
  fx = sy_ * ct;  fy = cy_ * ct;  fz = -st
  ux = sy_ * st;  uy = cy_ * st;  uz = ct
  cr = cos(rl)
  sr = sin(rl)
end

-- world -> camera space (right, up, depth); three return values
local function toCam(X, Y, Z)
  local dx = X - cpx
  local dy = Y - cpy
  local dz = Z - cpz
  return dx * rx + dy * ry,
         dx * ux + dy * uy + dz * uz,
         dx * fx + dy * fy + dz * fz
end

-- draw a segment given in camera space (near-plane clipped, rolled)
local function seg3(ax, ay, az, bx, by, bz, pat)
  if az < NEAR then
    if bz < NEAR then return end
    local t = (NEAR - az) / (bz - az)
    ax = ax + (bx - ax) * t
    ay = ay + (by - ay) * t
    az = NEAR
  elseif bz < NEAR then
    local t = (NEAR - bz) / (az - bz)
    bx = bx + (ax - bx) * t
    by = by + (ay - by) * t
    bz = NEAR
  end
  local f1 = FOCAL / az
  local f2 = FOCAL / bz
  local x1 = ax * f1
  local y1 = -ay * f1
  local x2 = bx * f2
  local y2 = -by * f2
  line(x1 * cr + y1 * sr + CX, -x1 * sr + y1 * cr + CY,
       x2 * cr + y2 * sr + CX, -x2 * sr + y2 * cr + CY, pat)
end

local function seg3w(X1, Y1, Z1, X2, Y2, Z2, pat)
  local ax, ay, az = toCam(X1, Y1, Z1)
  local bx, by, bz = toCam(X2, Y2, Z2)
  seg3(ax, ay, az, bx, by, bz, pat)
end

-- collision -----------------------------------------------------------
local function hit(px, py, pz)
  local ix = floor(px / S + 0.5)
  local iy = floor(py / S + 0.5)
  local iz = floor(pz / S + 0.5)
  local dx = abs(px - ix * S)
  local dy = abs(py - iy * S)
  local dz = abs(pz - iz * S)
  local okX = (px >= -T) and (px <= NX * S + T)
  local okY = (py >= -T) and (py <= NY * S + T)
  local okZ = (pz >= -T) and (pz <= NK * S + T)
  local gx = (ix >= 0) and (ix <= NX)
  local gy = (iy >= 0) and (iy <= NY)
  local gz = (iz >= 0) and (iz <= NK)
  if okX and gy and gz and dy < T and dz < T then return true end
  if okY and gx and gz and dx < T and dz < T then return true end
  if okZ and gx and gy and dx < T and dy < T then return true end
  if gz and iz >= 1 and dz < PT then
    local ci = floor(px / S)
    local cj = floor(py / S)
    if ci >= 0 and ci < NX and cj >= 0 and cj < NY and pan[pid(ci, cj, iz)] then
      return true
    end
  end
  return false
end

-- game logic --------------------------------------------------------
local function makePanels()
  for k = 1, NK do
    for j = 0, NY - 1 do
      for i = 0, NX - 1 do
        local solid = (random() < PANEL_P)
        if i == 1 and j == 1 then solid = false end   -- always one open shaft
        pan[pid(i, j, k)] = solid
      end
    end
  end
end

local function newTarget()
  for try = 1, 30 do
    local ci = rrange(0, NX - 1)
    local cj = rrange(0, NY - 1)
    local ck = rrange(0, NK - 1)
    local px = (ci + 0.5) * S
    local py = (cj + 0.5) * S
    local pz = (ck + 0.5) * S
    local dx = px - x
    local dy = py - y
    local dz = pz - z
    if sqrt(dx * dx + dy * dy + dz * dz) > 1.6 * S or try == 30 then
      tx = px; ty = py; tz = pz
      return
    end
  end
end

local function timeFor(sc)
  local t = TIME0 - 2 * sc
  if t < TIME_MIN then t = TIME_MIN end
  return t
end

local function startGame(now)
  score = 0
  reason = 0
  x = 1.5 * S; y = -0.8 * S; z = 0.5 * S
  vx = 0; vy = 0; vz = 0
  yaw = 0; rollA = 0; pitA = 0
  makePanels()
  newTarget()
  tleft = timeFor(0)
  lastT = now
  state = ST_PLAY
end

local function endGame(now, why)
  if score > best then best = score end
  reason = why
  state = ST_OVER
  stateT = now
end

local function readStick(src, dead)
  local v = getValue(src)
  if type(v) ~= "number" then return 0 end
  v = v / 1024
  if v > 1 then v = 1 end
  if v < -1 then v = -1 end
  local av = abs(v)
  if av <= dead then return 0 end
  av = (av - dead) / (1 - dead)
  if v < 0 then return -av end
  return av
end


-- stick shaping: expo 0 = linear, 100 = very soft around the centre
local function shape(v, ex)
  local e = ex / 100
  return (1 - e) * v + e * v * v * v
end

local function ratesReset()
  for i = 1, RT_N do rt[i] = RT_DEF[i] end
end

-- load the saved rates; anything missing or out of range keeps the defaults
local function ratesLoad()
  local f = io.open(CFG_FILE, "r")
  if not f then return end
  local data = io.read(f, 80)
  io.close(f)
  if type(data) ~= "string" then return end
  local tmp = {}
  local n = 0
  for num in string.gmatch(data, "%-?%d+") do
    n = n + 1
    tmp[n] = tonumber(num)
  end
  if n ~= RT_N then return end
  for i = 1, RT_N do
    local v = tmp[i]
    if v == nil or v < RT_MIN[i] or v > RT_MAX[i] then return end
  end
  for i = 1, RT_N do rt[i] = tmp[i] end
end

local function ratesSave()
  local f = io.open(CFG_FILE, "w")
  if not f then return end
  io.write(f, rt[1], ",", rt[2], ",", rt[3], ",", rt[4], ",",
           rt[5], ",", rt[6], ",", rt[7], "\n")
  io.close(f)
end

-- A stick used as a menu button. Returns direction (-1, 0, 1) when it
-- fires and how long it has been held. Fires on the first push, then
-- repeats after 0.4 s.
local function stickFire(src, nav, now)
  local v = readStick(src, 0.5)
  local d = 0
  if v > 0 then d = 1 elseif v < 0 then d = -1 end
  if d == 0 then
    nav.dir = 0
    return 0, 0
  end
  if d ~= nav.dir then
    nav.dir = d
    nav.t0 = now
    nav.t = now + 40
    return d, 0
  end
  if now >= nav.t then
    nav.t = now + 8
    return d, now - nav.t0
  end
  return 0, 0
end

-- a stick that is already pushed when a menu opens must be released first
local function armNav(now)
  local v = readStick("ail", 0.5)
  navH.dir = 0
  if v > 0 then navH.dir = 1 elseif v < 0 then navH.dir = -1 end
  navH.t0 = now
  navH.t = now + 40
  v = readStick("ele", 0.5)
  navV.dir = 0
  if v > 0 then navV.dir = 1 elseif v < 0 then navV.dir = -1 end
  navV.t0 = now
  navV.t = now + 40
end

local function update(dt, now)
  local roll = readStick("ail", 0.06)
  local pit  = readStick("ele", 0.06)
  local thr  = readStick("thr", HOVER_DEAD)
  local yws  = readStick("rud", 0.06)
  if invertP then pit = -pit end

  if flightMode == 0 then
    -- ANGLE: sticks set the tilt, the drone self-levels and hovers
    local k = dt * 8
    if k > 1 then k = 1 end
    local maxT = rt[7] * DEG
    rollA = rollA + (shape(roll, rt[2]) * maxT - rollA) * k
    pitA  = pitA  + (shape(pit,  rt[4]) * maxT - pitA)  * k
    yaw   = yaw + shape(yws, rt[6]) * rt[5] * DEG * dt

    local ar = (rollA / TILT_REF) * ACC
    local af = (pitA  / TILT_REF) * ACC
    local sy_ = sin(yaw)
    local cy_ = cos(yaw)
    local ax = ar * cy_ + af * sy_
    local ay = -ar * sy_ + af * cy_
    vx = vx + (ax - DRAG * vx) * dt
    vy = vy + (ay - DRAG * vy) * dt
    local kz = dt * 6
    if kz > 1 then kz = 1 end
    vz = vz + (thr * VZ_MAX - vz) * kz
  else
    -- ACRO: sticks set the rotation RATE, no self-levelling. The thrust
    -- points along the drone's up axis, so you must tilt to move and add
    -- throttle to hold height (throttle centre = hover when level).
    rollA = rollA + shape(roll, rt[2]) * rt[1] * DEG * dt
    pitA  = pitA  + shape(pit,  rt[4]) * rt[3] * DEG * dt
    yaw   = yaw   + shape(yws,  rt[6]) * rt[5] * DEG * dt
    if rollA > PI then rollA = rollA - 2 * PI end
    if rollA < -PI then rollA = rollA + 2 * PI end
    if pitA > PI then pitA = pitA - 2 * PI end
    if pitA < -PI then pitA = pitA + 2 * PI end

    local sp = sin(pitA)
    local cp = cos(pitA)
    local sf = sin(rollA)
    local cf = cos(rollA)
    local sy_ = sin(yaw)
    local cy_ = cos(yaw)
    local thrust = ACRO_G * (1 + ACRO_THR * thr)
    local tux = sy_ * sp * cf + cy_ * sf
    local tuy = cy_ * sp * cf - sy_ * sf
    local tuz = cp * cf
    vx = vx + (thrust * tux - ACRO_DRAG * vx) * dt
    vy = vy + (thrust * tuy - ACRO_DRAG * vy) * dt
    vz = vz + (thrust * tuz - ACRO_G - ACRO_DRAG * vz) * dt
  end

  local ox, oy, oz = x, y, z
  x = x + vx * dt
  y = y + vy * dt
  z = z + vz * dt

  local xmin = -3 * S
  local xmax = (NX + 3) * S
  local ymin = -3 * S
  local ymax = (NY + 3) * S
  local zmin = T + 0.5
  local zmax = (NK + 3) * S
  if x < xmin then x = xmin; vx = 0 end
  if x > xmax then x = xmax; vx = 0 end
  if y < ymin then y = ymin; vy = 0 end
  if y > ymax then y = ymax; vy = 0 end
  if z < zmin then z = zmin; vz = 0 end
  if z > zmax then z = zmax; vz = 0 end

  if hit(x, y, z) then
    if gameType == 1 then
      x = ox; y = oy; z = oz
      vx = -0.35 * vx; vy = -0.35 * vy; vz = -0.35 * vz
    else
      endGame(now, 1)
      return
    end
  end
  if gameType == 1 then return end

  local dx = tx - x
  local dy = ty - y
  local dz = tz - z
  if dx * dx + dy * dy + dz * dz < COLLECT_R * COLLECT_R then
    score = score + 1
    tleft = timeFor(score)
    newTarget()
  end

  tleft = tleft - dt
  if tleft <= 0 then
    tleft = 0
    endGame(now, 2)
  end
end

-- drawing -----------------------------------------------------------
local function drawLattice()
  for n = 1, NV do
    vcx[n], vcy[n], vcz[n] = toCam(vwx[n], vwy[n], vwz[n])
  end
  for m = 1, NM do
    local a = ma[m]
    local b = mb[m]
    local az = vcz[a]
    local bz = vcz[b]
    if (az > NEAR or bz > NEAR) and (az < DRAW_FAR or bz < DRAW_FAR) then
      local pat = SOLID_P
      if az > 130 and bz > 130 then pat = DOT_P end
      seg3(vcx[a], vcy[a], az, vcx[b], vcy[b], bz, pat)
    end
  end
end

-- scratch arrays for the slab fill (allocated once)
local sqx, sqy, sqz = {}, {}, {}      -- camera-space polygon (up to 5 corners)
local spx, spy = {}, {}               -- screen-space polygon
for i = 1, 5 do sqx[i] = 0; sqy[i] = 0; sqz[i] = 0; spx[i] = 0; spy[i] = 0 end
local ccx, ccy, ccz = {}, {}, {}      -- the 4 raw corners in camera space
for i = 1, 4 do ccx[i] = 0; ccy[i] = 0; ccz[i] = 0 end

-- Fill a concrete slab (a horizontal square) with solid scan lines so it
-- looks dark. Close slabs get every row, distant ones every second row.
local function fillSlab(x0, y0, zz, rowStep)
  ccx[1], ccy[1], ccz[1] = toCam(x0, y0, zz)
  ccx[2], ccy[2], ccz[2] = toCam(x0 + S, y0, zz)
  ccx[3], ccy[3], ccz[3] = toCam(x0 + S, y0 + S, zz)
  ccx[4], ccy[4], ccz[4] = toCam(x0, y0 + S, zz)
  -- clip the square against the camera near plane
  local n = 0
  for i = 1, 4 do
    local j = i + 1
    if j > 4 then j = 1 end
    local ain = ccz[i] >= NEAR
    local bin = ccz[j] >= NEAR
    if ain then
      n = n + 1
      sqx[n] = ccx[i]; sqy[n] = ccy[i]; sqz[n] = ccz[i]
    end
    if ain ~= bin then
      local t = (NEAR - ccz[i]) / (ccz[j] - ccz[i])
      n = n + 1
      sqx[n] = ccx[i] + (ccx[j] - ccx[i]) * t
      sqy[n] = ccy[i] + (ccy[j] - ccy[i]) * t
      sqz[n] = NEAR
    end
  end
  if n < 3 then return end
  -- project (with camera roll) to the screen
  local ymin = 99999
  local ymax = -99999
  for i = 1, n do
    local f = FOCAL / sqz[i]
    local ux_ = sqx[i] * f
    local uy_ = -sqy[i] * f
    spx[i] = ux_ * cr + uy_ * sr + CX
    spy[i] = -ux_ * sr + uy_ * cr + CY
    if spy[i] < ymin then ymin = spy[i] end
    if spy[i] > ymax then ymax = spy[i] end
  end
  local ya = floor(ymin)
  if ya < 0 then ya = 0 end
  local yb = floor(ymax)
  if yb > H - 1 then yb = H - 1 end
  if rowStep > 1 and ya % 2 == 1 then ya = ya + 1 end   -- steady, even rows
  local yy = ya
  while yy <= yb do
    local lo = 99999
    local hi = -99999
    for i = 1, n do
      local j = i + 1
      if j > n then j = 1 end
      local y1 = spy[i]
      local y2 = spy[j]
      if (y1 <= yy and yy < y2) or (y2 <= yy and yy < y1) then
        local xx = spx[i] + (yy - y1) * (spx[j] - spx[i]) / (y2 - y1)
        if xx < lo then lo = xx end
        if xx > hi then hi = xx end
      end
    end
    if hi >= lo then line(lo, yy, hi, yy, SOLID_P) end
    yy = yy + rowStep
  end
end

local function drawPanels()
  for k = 1, NK do
    for j = 0, NY - 1 do
      for i = 0, NX - 1 do
        if pan[pid(i, j, k)] then
          local x0 = i * S
          local y0 = j * S
          local zz = k * S
          local _, _, cz = toCam(x0 + S / 2, y0 + S / 2, zz)
          if cz > -S and cz < DRAW_FAR then
            local step = 2
            if cz < 45 then step = 1 end
            fillSlab(x0, y0, zz, step)
          end
        end
      end
    end
  end
end

local function drawTarget()
  local xc, yc, zc = toCam(tx, ty, tz)
  if zc > NEAR then
    local f = FOCAL / zc
    local sx0 = xc * f
    local sy0 = -yc * f
    local sx = sx0 * cr + sy0 * sr + CX
    local sy = -sx0 * sr + sy0 * cr + CY
    if sx > 4 and sx < W - 5 and sy > 10 and sy < H - 10 then
      local r = 6
      seg3w(tx - r, ty, tz, tx + r, ty, tz, SOLID_P)
      seg3w(tx, ty - r, tz, tx, ty + r, tz, SOLID_P)
      seg3w(tx, ty, tz - r, tx, ty, tz + r, SOLID_P)
      return
    end
  end
  -- marker off screen: arrow towards it
  local axx = abs(xc)
  local ayy = abs(yc)
  if zc > 0 and ayy > axx * 1.2 then
    if yc > 0 then
      lcd.drawText(CX - 4, 10, "^", MID)
    else
      lcd.drawText(CX - 4, H - 22, "v", MID)
    end
  elseif xc >= 0 then
    lcd.drawText(W - 10, CY - 6, ">", MID)
  else
    lcd.drawText(2, CY - 6, "<", MID)
  end
end

local function drawHud()
  fillBox(0, 0, 40, 9, ERASE_F)
  if gameType == 1 then
    lcd.drawText(1, 1, "FREE", SML)
  else
    lcd.drawText(1, 1, "SCORE", SML)
    lcd.drawNumber(32, 1, score, SML)
  end
  fillBox(42, 0, 44, 9, ERASE_F)
  if camMode == 0 then
    lcd.drawText(52, 1, "FPV", SML)
  else
    lcd.drawText(48, 1, "CHASE", SML)
  end
  fillBox(86, 0, 42, 9, ERASE_F)
  if gameType == 1 then
    lcd.drawText(88, 1, "SPD", SML)
    lcd.drawNumber(108, 1, floor(sqrt(vx * vx + vy * vy + vz * vz)), SML)
  else
    lcd.drawText(88, 1, "TIME", SML)
    lcd.drawNumber(114, 1, floor(tleft), SML)
  end
  fillBox(0, 55, 42, 9, ERASE_F)
  lcd.drawText(1, 56, "ALT", SML)
  lcd.drawNumber(21, 56, floor(z), SML)
  fillBox(86, 55, 42, 9, ERASE_F)
  if gameType == 0 then
    lcd.drawText(88, 56, "DST", SML)
    local dx = tx - x
    local dy = ty - y
    local dz = tz - z
    lcd.drawNumber(108, 56, floor(sqrt(dx * dx + dy * dy + dz * dz)), SML)
  end
  fillBox(44, 55, 40, 9, ERASE_F)
  if flightMode == 0 then
    lcd.drawText(52, 56, "ANGLE", SML)
  else
    lcd.drawText(52, 56, "ACRO", SML)
  end
  if camMode == 0 then
    line(CX - 3, CY, CX - 1, CY, SOLID_P)
    line(CX + 1, CY, CX + 3, CY, SOLID_P)
    line(CX, CY - 3, CX, CY - 1, SOLID_P)
    line(CX, CY + 1, CX, CY + 3, SOLID_P)
  end
end

-- camera: FPV (from the drone) or CHASE (behind and above it)
local function setView()
  if camMode == 0 then
    setCam(x, y, z, yaw, pitA - CAM_UP, rollA)
  else
    local ccx = x - sin(yaw) * CH_D
    local ccy = y - cos(yaw) * CH_D
    local ccz = z + CH_H
    -- above the roof the chase camera tilts further down, so the roof of
    -- the building stays in view from above
    local cp = CH_PITCH
    if z > NK * S then cp = cp + 0.6 * (z - NK * S) / (3 * S) end
    setCam(ccx, ccy, ccz, yaw, cp, 0)
  end
end

-- little cross on the ground under the drone (height cue)
local function drawShadow()
  seg3w(x - 4, y, 0, x + 4, y, 0, SOLID_P)
  seg3w(x, y - 4, 0, x, y + 4, 0, SOLID_P)
end

-- wireframe quad drawn in the chase view (follows yaw, pitch and roll)
local function drawDrone3D()
  local sy_ = sin(yaw)
  local cy_ = cos(yaw)
  local st = sin(pitA)
  local ct = cos(pitA)
  local sf = sin(rollA)
  local cf = cos(rollA)
  local bfx = sy_ * ct
  local bfy = cy_ * ct
  local bfz = -st
  local r0x = cy_
  local r0y = -sy_
  local u0x = sy_ * st
  local u0y = cy_ * st
  local u0z = ct
  local brx = r0x * cf - u0x * sf
  local bry = r0y * cf - u0y * sf
  local brz = -u0z * sf
  for a = -1, 1, 2 do
    for b = -1, 1, 2 do
      local tx_ = x + 4.95 * (a * bfx + b * brx)
      local ty_ = y + 4.95 * (a * bfy + b * bry)
      local tz_ = z + 4.95 * (a * bfz + b * brz)
      seg3w(x, y, z, tx_, ty_, tz_, SOLID_P)
      seg3w(tx_ - 2.5 * bfx, ty_ - 2.5 * bfy, tz_ - 2.5 * bfz,
            tx_ + 2.5 * bfx, ty_ + 2.5 * bfy, tz_ + 2.5 * bfz, SOLID_P)
      seg3w(tx_ - 2.5 * brx, ty_ - 2.5 * bry, tz_ - 2.5 * brz,
            tx_ + 2.5 * brx, ty_ + 2.5 * bry, tz_ + 2.5 * brz, SOLID_P)
    end
  end
  seg3w(x, y, z, x + 11 * bfx, y + 11 * bfy, z + 11 * bfz, DOT_P)
end

-- ground grid and arena border so the building has a sense of scale
local function drawGround()
  local g0 = -3 * S
  local gx1 = (NX + 3) * S
  local gy1 = (NY + 3) * S
  for i = -3, NX + 3 do
    seg3w(i * S, g0, 0, i * S, gy1, 0, DOT_P)
  end
  for j = -3, NY + 3 do
    seg3w(g0, j * S, 0, gx1, j * S, 0, DOT_P)
  end
  seg3w(g0, g0, 0, gx1, g0, 0, SOLID_P)
  seg3w(g0, gy1, 0, gx1, gy1, 0, SOLID_P)
  seg3w(g0, g0, 0, g0, gy1, 0, SOLID_P)
  seg3w(gx1, g0, 0, gx1, gy1, 0, SOLID_P)
end

-- simple outdoor scenery: trees and parked cars around the building
-- Kept as wireframe geometry so it remains readable on a 128x64 display.
local function drawTree(tx, ty, h)
  local top = h
  seg3w(tx, ty, 0, tx, ty, top * 0.48, SOLID_P)
  seg3w(tx - 2, ty, top * 0.48, tx + 2, ty, top * 0.48, SOLID_P)
  seg3w(tx, ty - 2, top * 0.48, tx, ty + 2, top * 0.48, SOLID_P)
  -- three-tier triangular canopy
  seg3w(tx, ty, top, tx - 8, ty, top * 0.38, SOLID_P)
  seg3w(tx, ty, top, tx + 8, ty, top * 0.38, SOLID_P)
  seg3w(tx - 8, ty, top * 0.38, tx + 8, ty, top * 0.38, SOLID_P)
  seg3w(tx, ty - 7, top * 0.78, tx - 6, ty, top * 0.25, DOT_P)
  seg3w(tx, ty - 7, top * 0.78, tx + 6, ty, top * 0.25, DOT_P)
end

local function drawCar(cx0, cy0)
  local z0 = 0
  -- compact box body and cabin
  seg3w(cx0 - 8, cy0 - 4, z0 + 3, cx0 + 8, cy0 - 4, z0 + 3, SOLID_P)
  seg3w(cx0 - 8, cy0 + 4, z0 + 3, cx0 + 8, cy0 + 4, z0 + 3, SOLID_P)
  seg3w(cx0 - 8, cy0 - 4, z0 + 3, cx0 - 8, cy0 + 4, z0 + 3, SOLID_P)
  seg3w(cx0 + 8, cy0 - 4, z0 + 3, cx0 + 8, cy0 + 4, z0 + 3, SOLID_P)
  seg3w(cx0 - 5, cy0 - 3, 3, cx0 - 3, cy0 - 2, 7, SOLID_P)
  seg3w(cx0 + 5, cy0 - 3, 3, cx0 + 3, cy0 - 2, 7, SOLID_P)
  seg3w(cx0 - 3, cy0 - 2, 7, cx0 + 3, cy0 - 2, 7, SOLID_P)
  seg3w(cx0 - 5, cy0 + 3, 3, cx0 - 3, cy0 + 2, 7, SOLID_P)
  seg3w(cx0 + 5, cy0 + 3, 3, cx0 + 3, cy0 + 2, 7, SOLID_P)
  seg3w(cx0 - 3, cy0 + 2, 7, cx0 + 3, cy0 + 2, 7, SOLID_P)
end

local function drawScenery()
  drawTree(-S * 1.7, S * 0.2, 23)
  drawTree(-S * 1.9, S * 2.0, 27)
  drawTree((NX + 1.7) * S, S * 0.4, 25)
  drawTree((NX + 1.9) * S, S * 2.4, 22)
  drawTree(S * 1.0, (NY + 1.7) * S, 24)
  drawCar(-S * 1.35, S * 1.4)
  drawCar((NX + 1.35) * S, S * 2.0)
end

local function drawScene()
  lcd.clear()
  setView()
  drawGround()
  drawScenery()
  drawLattice()
  drawPanels()
  if gameType == 0 then drawTarget() end
  drawShadow()
  if camMode == 1 then drawDrone3D() end
  drawHud()
end

local function drawDroneAt(dx, dy)
  fillBox(dx - 6, dy - 5, 13, 11, ERASE_F)
  line(dx - 3, dy - 2, dx + 3, dy + 2, SOLID_P)
  line(dx - 3, dy + 2, dx + 3, dy - 2, SOLID_P)
  fillBox(dx - 1, dy - 1, 3, 3, FORCE_F)
  fillBox(dx - 5, dy - 4, 3, 2, FORCE_F)
  fillBox(dx + 3, dy - 4, 3, 2, FORCE_F)
  fillBox(dx - 5, dy + 3, 3, 2, FORCE_F)
  fillBox(dx + 3, dy + 3, 3, 2, FORCE_F)
end

local function drawTitle()
  lcd.clear()
  setCam(1.5 * S, -2.6 * S, 1.9 * S, 0, 0.30, 0)
  drawLattice()
  fillBox(5, 2, 118, 60, ERASE_F)
  lcd.drawRectangle(5, 2, 118, 60, FORCE_F)
  lcd.drawText(32, 5, "PARASIM", MID)
  lcd.drawText(12, 19, "BUILDING", SML)
  lcd.drawText(70, 19, "BEST", SML)
  lcd.drawNumber(94, 19, best, SML)
  lcd.drawText(8, 27 + (menuSel - 1) * 8, ">", SML)
  lcd.drawText(16, 27, "MODE", SML)
  if flightMode == 0 then
    lcd.drawText(48, 27, "<ANGLE>", SML)
  else
    lcd.drawText(48, 27, "<ACRO>", SML)
  end
  lcd.drawText(16, 35, "GAME", SML)
  if gameType == 0 then
    lcd.drawText(48, 35, "<CHALLENGE>", SML)
  else
    lcd.drawText(48, 35, "<FREESTYLE>", SML)
  end
  lcd.drawText(16, 43, "RATES", SML)
  lcd.drawText(48, 43, "<EDIT>", SML)
  lcd.drawText(16, 51, "CAMERA", SML)
  lcd.drawText(48, 51, "<SET>", SML)
  if invertP then lcd.drawText(100, 43, "INV", SML) end
  lcd.drawText(10, 59, "ENTER=GO EXIT=QUIT", SML)
  drawDroneAt(110, 12)
end

local function drawCameraSettings()
  lcd.clear()
  lcd.drawText(1, 1, "CAMERA SETTINGS", SML)
  lcd.drawText(79, 1, "EXIT: BACK", SML)
  fillBox(0, 9, W, 1, FORCE_F)
  local labels = { "DISTANCE", "HEIGHT", "LOOK DOWN" }
  local vals = { CH_D, CH_H, floor(CH_PITCH * 100 + 0.5) }
  local units = { "u", "u", "%" }
  for i = 1, 3 do
    local yy = 17 + (i - 1) * 12
    if camSel == i then lcd.drawText(1, yy, ">", SML) end
    lcd.drawText(10, yy, labels[i], SML)
    lcd.drawNumber(91, yy, vals[i], SML)
    lcd.drawText(115, yy, units[i], SML)
  end
  lcd.drawText(3, 55, "STICK UP/DN SELECT", SML)
end

local function drawOver()
  fillBox(14, 6, 100, 52, ERASE_F)
  lcd.drawRectangle(14, 6, 100, 52, FORCE_F)
  if reason == 2 then
    lcd.drawText(28, 10, "TIME UP", MID)
  else
    lcd.drawText(28, 10, "CRASHED", MID)
  end
  lcd.drawText(20, 26, "SCORE", SML)
  lcd.drawNumber(50, 26, score, SML)
  lcd.drawText(70, 26, "BEST", SML)
  lcd.drawNumber(94, 26, best, SML)
  lcd.drawText(20, 38, "ENTER: RETRY", SML)
  lcd.drawText(20, 47, "EXIT: MENU", SML)
end

local function drawRates()
  lcd.clear()
  lcd.drawText(1, 1, "RATES", SML)
  lcd.drawText(72, 1, "EXIT:SAVE", SML)
  fillBox(0, 9, W, 1, FORCE_F)
  local top = rateSel - 2
  if top < 1 then top = 1 end
  if top > RT_N + 1 - 5 then top = RT_N + 1 - 5 end
  for i = 0, 5 do
    local idx = top + i
    local yy = 12 + i * 8
    if idx == rateSel then lcd.drawText(1, yy, ">", SML) end
    lcd.drawText(9, yy, RT_LABEL[idx], SML)
    if idx <= RT_N then
      lcd.drawNumber(90, yy, rt[idx], SML)
      if idx == 2 or idx == 4 or idx == 6 then
        lcd.drawText(116, yy, "%", SML)
      elseif idx ~= 7 then
        lcd.drawText(116, yy, "/s", SML)      end
    else
      lcd.drawText(90, yy, "<GO>", SML)
    end
  end
end

-- EdgeTX entry points ------------------------------------------------
local function init()
  if math.randomseed then math.randomseed(getTime()) end
  state = ST_TITLE
  stateT = getTime()
  menuSel = 1
  pcall(ratesLoad)   -- never let a file problem stop the game
  armNav(getTime())
end

local function run(event, touchState)
  local now = getTime()
  local enter = isKey(event, EV_ENTER_A, EV_ENTER_B)
  local exit  = isKey(event, EV_EXIT_A, EV_EXIT_B)

  if state == ST_TITLE then
    if exit then return 1 end
    if enter and (now - stateT) > 25 then
      startGame(now)
    elseif isKey(event, EV_NEXT, EV_INC) then
      flightMode = 1 - flightMode
    elseif isKey(event, EV_PREV, EV_DEC) then
      invertP = not invertP
    end
    if state == ST_TITLE then
      -- right stick: up/down moves the cursor, left/right changes the row
      -- (assumes stick up reads positive, like the rest of the game)
      local dv, hv = stickFire("ele", navV, now)
      if dv ~= 0 and hv == 0 then
        menuSel = menuSel - dv
        if menuSel < 1 then menuSel = 4 end
        if menuSel > 4 then menuSel = 1 end
      end
      local dh, hh = stickFire("ail", navH, now)
      if dh ~= 0 and hh == 0 then
        if menuSel == 1 then
          flightMode = 1 - flightMode
        elseif menuSel == 2 then
          gameType = 1 - gameType
        elseif menuSel == 3 then
          state = ST_RATES
          stateT = now
          rateSel = 1
          armNav(now)
        else
          state = ST_CAMERA
          stateT = now
          camSel = 1
          armNav(now)
        end
      end
    end
  elseif state == ST_CAMERA then
    if exit or enter then
      state = ST_TITLE
      stateT = now
      armNav(now)
    else
      local dv = stickFire("ele", navV, now)
      if dv ~= 0 then
        camSel = camSel - dv
        if camSel < 1 then camSel = 3 end
        if camSel > 3 then camSel = 1 end
      end
      local dh, hh = stickFire("ail", navH, now)
      if dh ~= 0 then
        if camSel == 1 then
          CH_D = clampi(CH_D + dh * 2, 20, 90)
        elseif camSel == 2 then
          CH_H = clampi(CH_H + dh * 2, 5, 55)
        else
          CH_PITCH = CH_PITCH + dh * 0.05
          if CH_PITCH < 0.10 then CH_PITCH = 0.10 end
          if CH_PITCH > 1.10 then CH_PITCH = 1.10 end
        end
      end
    end
  elseif state == ST_PLAY then
    if exit then
      state = ST_TITLE
      stateT = now
      armNav(now)
    else
      if enter then camMode = 1 - camMode end
      local dt = (now - lastT) / 100
      lastT = now
      if dt < 0 then dt = 0 end
      if dt > 0.08 then dt = 0.08 end
      update(dt, now)
    end
  elseif state == ST_RATES then
    if exit or enter then
      pcall(ratesSave)
      state = ST_TITLE
      stateT = now
      armNav(now)
    else
      local dv = stickFire("ele", navV, now)
      if dv ~= 0 then
        rateSel = rateSel - dv
        if rateSel < 1 then rateSel = RT_N + 1 end
        if rateSel > RT_N + 1 then rateSel = 1 end
      end
      local dh, hh = stickFire("ail", navH, now)
      if isKey(event, EV_INC, EV_NEXT) then dh = 1; hh = 0 end
      if isKey(event, EV_DEC, EV_PREV) then dh = -1; hh = 0 end
      if dh ~= 0 then
        if rateSel > RT_N then
          if hh == 0 then
            ratesReset()
            pcall(ratesSave)
          end
        else
          local mult = 1
          if hh > 120 then mult = 5 end      -- after 1.2 s it runs faster
          local v = rt[rateSel] + dh * RT_STEP[rateSel] * mult
          if v < RT_MIN[rateSel] then v = RT_MIN[rateSel] end
          if v > RT_MAX[rateSel] then v = RT_MAX[rateSel] end
          rt[rateSel] = v
        end
      end
    end
  else
    if exit then
      state = ST_TITLE
      stateT = now
      armNav(now)
    elseif enter and (now - stateT) > 50 then
      startGame(now)
    end
  end

  if state == ST_TITLE then
    drawTitle()
  elseif state == ST_RATES then
    drawRates()
  elseif state == ST_CAMERA then
    drawCameraSettings()
  elseif state == ST_PLAY then
    drawScene()
  else
    drawScene()
    drawOver()
  end
  if lcd.refresh then lcd.refresh() end
  return 0
end

return { init = init, run = run }