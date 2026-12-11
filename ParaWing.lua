-- PARAWING OS lean v1.2 - fixed-wing flight sim (ParaSim family)
-- EdgeTX One-Time (Tools) script, 128x64 mono, RadioMaster Pocket
-- Install: /SCRIPTS/TOOLS/ParaWing.lua   (SYS -> Tools -> ParaWing)
-- Controls (Mode 2): LEFT V throttle, RIGHT V elevator, RIGHT H aileron,
--   LEFT H rudder. SA = gear (up/down), SB = camera (chase/cockpit/map).
--   ENTER = start/retry, in flight cycles camera. EXIT = menu (menu: quit)
--   Menu: RIGHT stick up/down = cursor, left/right = change / start.
-- API (as in PARASIM.lua): lcd.clear, lcd.drawLine(x1,y1,x2,y2,pat,flags),
--   lcd.drawFilledRectangle, lcd.drawRectangle, lcd.drawText,
--   lcd.drawNumber, lcd.refresh, getValue, getTime, LCD_W, playTone
local sin,cos,abs,floor=math.sin,math.cos,math.abs,math.floor
local sqrt=math.sqrt
local rnd=math.random
local PI=3.14159265
local TAU=PI*2
local G=9.81
local function max(a,b) if a>b then return a end return b end
local function min(a,b) if a<b then return a end return b end
local function tan(a) return sin(a)/cos(a) end
local VS,VR,AS=8.5,16,0.3
local W=LCD_W or 128
local CX,CY,FOC=W/2,32,76
local FORCE_F=FORCE or 0
local ERASE_F=ERASE or 0
local SOLID_P=SOLID or 0
local DOT_P=DOTTED or SOLID_P
local SML=SMLSIZE or 0
local MID=MIDSIZE or 0
local INV=INVERS or 0
local BLK=BLINK or 0
local EE_A,EE_B=EVT_VIRTUAL_ENTER,EVT_ENTER_BREAK
local EX_A,EX_B=EVT_EXIT_BREAK,EVT_VIRTUAL_EXIT
local EN_A,EN_B=EVT_VIRTUAL_NEXT,EVT_VIRTUAL_INC
local EP_A,EP_B=EVT_VIRTUAL_PREV,EVT_VIRTUAL_DEC
local EG_A=EVT_VIRTUAL_NEXT_PAGE
local kEnter,kExit,kNext,kPrev,kPage=false,false,false,false,false
local sT,gotThr,cprev=0,false,nil
local function isk(e,a,b) return e~=0 and (e==a or e==b) end
-- config: change names here for other mappings, REV.ele=true to reverse
local SRC={thr="thr",ele="ele",ail="ail",rud="rud"}
local REV={}
local gs,mis,dif,cur,cam=0,1,2,1,1
local best={0,0,0,0,0}
local MN={"TAKEOFF","NAVIGATE","STALL REC","LANDING","RINGS"}
local DN={"EASY","NORMAL","HARD"}
local WS={0,2.5,5}
local TB={0,0.7,1.6}
local LV={0.7,0.3,0.06}
local SK={4.5,3.5,2.6}
local MU={0.8,1,1.3}
local GW={20,14,10}
local GT={0,150,45,0.33,180,380,55,1.03,420,420,60,1.92,600,200,55,3.05,450,-60,50,4.08,180,-120,45,4.45}
local A,M={},{}
local wx,wy,gv,gt,tgv,sd=0,0,0,0,0,1
local TH,EL,AI,RU=0,0,0,0
local lt,acc=0,0
local arm={ele=false,ail=false}
local ok,why,score,nb=false,"",0,false
local cx0,cy0,cz0,csh,cch,csp,ccp,csr,ccr,cp=0,0,0,0,1,0,1,0,1,0
local X0,X1,Y0,Y1=0,W-1,9,54
local GX,GY,GZ,GH={},{},{},{}
local gn,gi,gp,gr,ring=0,1,-1,14,false
local fin
local function wrap(a) return (a+PI)%TAU-PI end
local function ax(k)
 local v=getValue(SRC[k])
 if type(v)~="number" then return 0 end
 v=v/1024
 if v>1 then v=1 elseif v<-1 then v=-1 end
 if REV[k] then v=-v end
 return v
end
local function ex(x) return x*0.75+0.25*x*x*x end
local function readin()
 AI=ex(ax("ail")); EL=ex(ax("ele")); RU=ex(ax("rud"))
 local t=getValue(SRC.thr)
 gotThr=type(t)=="number"
 TH=gotThr and min(1,max(0,(ax("thr")+1)*0.5)) or 0
end
local function edge(k,v)
 if abs(v)<0.35 then arm[k]=true return 0 end
 if arm[k] and abs(v)>0.75 then arm[k]=false return v>0 and 1 or -1 end
 return 0
end
-- 3D
local function setcam(x,y,z,h,p,r)
 cx0,cy0,cz0=x,y,z
 csh,cch,csp,ccp,csr,ccr=sin(h),cos(h),sin(p),cos(p),sin(r),cos(r)
 cp=p
end
local c0,c1=0,1
local function ci(v,lo,hi) v=floor(v+0.5) if v<lo then return lo elseif v>hi then return hi end return v end
local function ct(p,q)
 if p==0 then return q>=0 end
 local r=q/p
 if p<0 then
  if r>c1 then return false elseif r>c0 then c0=r end
 else
  if r<c0 then return false elseif r<c1 then c1=r end
 end
 return true
end
local function ln(x1,y1,x2,y2,p)
 if x1~=x1 or y1~=y1 or x2~=x2 or y2~=y2 then return end
 if abs(x1)>1e6 or abs(y1)>1e6 or abs(x2)>1e6 or abs(y2)>1e6 then return end
 local dx,dy=x2-x1,y2-y1
 c0,c1=0,1
 if ct(-dx,x1-X0) and ct(dx,X1-x1) and ct(-dy,y1-Y0) and ct(dy,Y1-y1) then
  lcd.drawLine(ci(x1+c0*dx,X0,X1),ci(y1+c0*dy,Y0,Y1),ci(x1+c1*dx,X0,X1),ci(y1+c1*dy,Y0,Y1),p or SOLID_P,FORCE_F)
 end
end
local function rl(a,b,sr,cr,x1,y1,x2,y2,p)
 ln(a+x1*cr-y1*sr,b-(x1*sr+y1*cr),a+x2*cr-y2*sr,b-(x2*sr+y2*cr),p)
end
local function pj(x,y,z)
 local dx,dy,dz=x-cx0,y-cy0,z-cz0
 local f=dx*csh+dy*cch
 local r=dx*cch-dy*csh
 local f2=f*ccp+dz*csp
 local u=dz*ccp-f*csp
 if f2<0.5 then return nil end
 local k=FOC/f2
 local X,Y=r*k,u*k
 return CX+X*ccr-Y*csr,CY-(X*csr+Y*ccr)
end
local function dep(x,y,z)
 local dx,dy,dz=x-cx0,y-cy0,z-cz0
 return (dx*csh+dy*cch)*ccp+dz*csp
end
local function l3(ax1,ay1,az1,bx,by,bz,p)
 local fa,fb=dep(ax1,ay1,az1),dep(bx,by,bz)
 if fa<1 and fb<1 then return end
 if fa<1 then
  local t=(1-fa)/(fb-fa)
  ax1,ay1,az1=ax1+(bx-ax1)*t,ay1+(by-ay1)*t,az1+(bz-az1)*t
 elseif fb<1 then
  local t=(1-fb)/(fa-fb)
  bx,by,bz=bx+(ax1-bx)*t,by+(ay1-by)*t,bz+(az1-bz)*t
 end
 local x1,y1=pj(ax1,ay1,az1)
 local x2,y2=pj(bx,by,bz)
 if x1 and x2 then ln(x1,y1,x2,y2,p) end
end
local function gate(i,s)
 local x,y,z=GX[i],GY[i],GZ[i]
 local r=gr*s
 local rx,ry=cos(GH[i])*r,-sin(GH[i])*r
 if ring then
  local px,py,pz
  for k=0,8 do
   local c,sn=cos(k*0.7854),sin(k*0.7854)
   local qx,qy,qz=x+rx*c,y+ry*c,z+r*sn
   if k>0 then l3(px,py,pz,qx,qy,qz) end
   px,py,pz=qx,qy,qz
  end
 else
  local v=r*0.8
  l3(x-rx,y-ry,z-v,x+rx,y+ry,z-v)
  l3(x+rx,y+ry,z-v,x+rx,y+ry,z+v)
  l3(x+rx,y+ry,z+v,x-rx,y-ry,z+v)
  l3(x-rx,y-ry,z+v,x-rx,y-ry,z-v)
 end
end
local function scene()
 local y0=-FOC*tan(min(1.2,max(-1.2,cp)))
 rl(CX,CY,csr,ccr,-220,y0,220,y0)
 local gx,gy=floor(cx0/100)*100,floor(cy0/100)*100
 for i=-3,3 do
  l3(gx+i*100,cy0-400,0,gx+i*100,cy0+400,0,DOT_P)
  l3(cx0-400,gy+i*100,0,cx0+400,gy+i*100,0,DOT_P)
 end
 l3(-7,-100,0,-7,140,0); l3(7,-100,0,7,140,0)
 l3(-7,-100,0,7,-100,0); l3(-7,140,0,7,140,0)
 l3(0,-100,0,0,140,0,DOT_P)
 for i=gi,min(gn,gi+2) do
  gate(i,1)
  if i==gi then gate(i,0.8) end
 end
end
local function plane()
 local sr,cr,sp,cpp,sy,cy=sin(A.phi),cos(A.phi),sin(A.th),cos(A.th),sin(A.psi),cos(A.psi)
 local P={0,1.6,0,0,-1.3,0,-1.7,-0.5,0,0,0.4,0,1.7,-0.5,0,-0.7,-1.2,0,0.7,-1.2,0,0,-1.1,0.8}
 local X,Y,Z={},{},{}
 for i=1,8 do
  local bx,by,bz=P[i*3-2]*1.4,P[i*3-1]*1.4,P[i*3]*1.4
  local x1=bx*cr+bz*sr
  local z1=-bx*sr+bz*cr
  local y2=by*cpp-z1*sp
  local z2=by*sp+z1*cpp
  X[i]=A.x+x1*cy+y2*sy; Y[i]=A.y-x1*sy+y2*cy; Z[i]=A.z+0.3+z2
 end
 local L={1,2,3,4,4,5,6,7,2,8}
 for i=1,9,2 do l3(X[L[i]],Y[L[i]],Z[L[i]],X[L[i+1]],Y[L[i+1]],Z[L[i+1]]) end
 if A.z>0.4 then l3(A.x-1.5,A.y,0.05,A.x+1.5,A.y,0.05) end
end
local function cockpit()
 for k=-2,2 do
  if k~=0 then
   local e=k*0.175
   if abs(e-cp)<1.2 then
    local y=FOC*tan(e-cp)
    if abs(y)<70 then rl(CX,CY,csr,ccr,-9,y,9,y,k<0 and DOT_P or SOLID_P) end
   end
  end
 end
 ln(CX-10,CY,CX-4,CY); ln(CX+4,CY,CX+10,CY); ln(CX,CY-2,CX,CY+2)
end
local function top()
 local function mx(x) return CX+(x-A.x)*0.12 end
 local function my(y) return CY-(y-A.y)*0.12 end
 ln(mx(-7),my(-100),mx(7),my(-100)); ln(mx(7),my(-100),mx(7),my(140))
 ln(mx(7),my(140),mx(-7),my(140)); ln(mx(-7),my(140),mx(-7),my(-100))
 for i=gi,gn do
  local rx,ry=cos(GH[i])*gr,-sin(GH[i])*gr
  ln(mx(GX[i]-rx),my(GY[i]-ry),mx(GX[i]+rx),my(GY[i]+ry))
 end
 local a=A.psi
 local nx,ny=CX+sin(a)*6,CY-cos(a)*6
 local lx,ly=CX+sin(a+2.5)*4,CY-cos(a+2.5)*4
 local rx,ry=CX+sin(a-2.5)*4,CY-cos(a-2.5)*4
 ln(nx,ny,lx,ly); ln(nx,ny,rx,ry); ln(lx,ly,rx,ry)
 lcd.drawText(120,10,"N",SML)
end
-- physics
local function land()
 local s=-A.v*sin(A.g)
 local r
 if not A.gear then r="GEAR UP"
 elseif s>SK[dif] then r="HARD LANDING"
 elseif abs(A.phi)>0.35 then r="WING STRIKE"
 elseif A.th<-0.15 then r="NOSE FIRST" end
 if r then A.cr=true fin(false,r) return end
 A.v=max(0,A.v*cos(A.g)+wx*sin(A.psi)+wy*cos(A.psi))
 A.z,A.g,A.phi,A.gnd,A.st=0,0,0,true,false
 M.sk,M.tx,M.ty,M.th=s,A.x,A.y,abs(wrap(A.psi))
end
local function phys(dt)
 A.t=A.t+dt
 gt=gt-dt
 if gt<=0 then gt=0.2+rnd()*0.5; tgv=(rnd()-0.5)*2*TB[dif] end
 gv=gv+(tgv-gv)*min(1,dt*2.5)
 A.thr=A.thr+(TH-A.thr)*min(1,dt*4)
 local el=-EL
 local hw=-(wx*sin(A.psi)+wy*cos(A.psi))
 if A.gnd then
  local va=max(0,A.v+hw)
  local mu=(abs(A.x)<=8 and A.y>=-105 and A.y<=145) and 0.03 or 0.14
  if not A.gear then mu=0.4 end
  local br=(TH<0.05 and A.v<10) and 1.2 or 0
  A.v=max(0,A.v+(A.thr*5*max(0.2,1-A.v/55)-0.005*va*va-mu*G*min(1,A.v*3)-br)*dt)
  A.psi=(A.psi+RU*0.5*min(1,A.v/5)*dt)%TAU
  local t=(va>6) and max(0,el)*0.45 or 0
  A.th=A.th+(t-A.th)*min(1,dt*3)
  A.g,A.phi,A.al,A.st,A.wn=0,0,A.th,false,false
  A.x=A.x+A.v*sin(A.psi)*dt; A.y=A.y+A.v*cos(A.psi)*dt
  A.d=A.d+A.v*dt
  if G*(va/VS)*(va/VS)*(A.th+0.04)/0.34>G*1.02 then A.gnd=false; A.v=va; A.g=0.02 end
 else
  local V=max(A.v,1.5)
  local au=min(1.3,max(0.08,(V/VR)*(V/VR)))
  local al=min(0.8,max(-0.8,A.th-A.g+gv/V))
  A.al=al
  if A.st then
   if al<AS-0.04 then A.st=false end
  elseif al>AS then A.st=true; sd=(rnd()<0.5) and -1 or 1 end
  local dp=A.st and min(1,max(0,(al-AS)/0.08)) or 0
  A.wn=al>0.24 or V<VS*1.1
  local c
  if al>AS then c=max(0.25,1-(al-AS)*5)
  elseif al<-AS then c=min(-0.1,-0.76-(al+AS)*4)
  else c=(al+0.04)/0.34 end
  local aL=G*(V/VS)*(V/VS)*c
  local kp=3*(0.3+0.7*min(1,au))
  A.th=min(1.45,max(-1.45,A.th+min(1.8,max(-1.8,kp*(0.06+el*0.3-al)-1.2*dp))*dt))
  local ar=min(1.2,max(0.15,au))
  A.phi=min(1.5,max(-1.5,A.phi+(AI*3*ar+RU*0.35*ar-A.phi*LV[dif]*min(1,au)+(rnd()-0.5)*gv*0.3+sd*1.1*dp)*dt))
  local cg=max(0.2,cos(A.g))
  A.psi=(A.psi+(aL*sin(A.phi)/(V*cg)+RU*0.6*ar-AI*0.1*ar)*dt)%TAU
  A.g=min(1.45,max(-1.45,A.g+(aL*cos(A.phi)-G*cos(A.g))/V*dt))
  local n=aL/G
  local D=0.005*V*V+60*n*n/(V*V)
  if A.gear then D=D+0.0025*V*V end
  if A.st then D=D+0.004*V*V end
  A.v=min(50,max(1,A.v+(A.thr*5*max(0.2,1-V/55)-D-G*sin(A.g))*dt))
  local vh=A.v*cos(A.g)
  local vx,vy=vh*sin(A.psi)+wx,vh*cos(A.psi)+wy
  A.x=A.x+vx*dt; A.y=A.y+vy*dt; A.z=A.z+A.v*sin(A.g)*dt
  A.d=A.d+sqrt(vx*vx+vy*vy)*dt
  if A.wn then
   M.tw=(M.tw or 0)-dt
   if M.tw<=0 then M.tw=0.5; if playTone then playTone(1800,60,0) end end
  end
  if A.z<=0 then land() end
 end
 if gs==1 and (abs(A.x)>1800 or abs(A.y)>1800) then fin(false,"OUT OF RANGE") end
end
-- missions
local function gstep()
 local i=gi
 if i>gn then return end
 local sh,ch=sin(GH[i]),cos(GH[i])
 local dx,dy=A.x-GX[i],A.y-GY[i]
 local d=dx*sh+dy*ch
 local done=false
 if gp<0 and d>=0 then
  local lat=dx*ch-dy*sh
  local dz=A.z-GZ[i]
  local off=sqrt(lat*lat+dz*dz)
  local hit
  if ring then hit=off<=gr else hit=abs(lat)<=gr and abs(dz)<=gr*0.8 end
  if hit then
   local f=off/gr
   if mis==2 then
    M.pts=M.pts+100*(1-0.5*f)
    if abs(wrap(A.psi-GH[i]))<0.35 and abs(dz)<8 then M.pts=M.pts+50 end
   else
    M.pts=M.pts+100*(1-0.6*f)
    if A.v>14 and A.v<25 then M.pts=M.pts+30 end
   end
   M.pts=floor(M.pts)
   if playTone then playTone(2400,70,0) end
  else M.miss=M.miss+1 end
  done=true
 elseif d>90 then M.miss=M.miss+1; done=true end
 if done then
  gi=gi+1
  gp=-1
 else gp=d end
end
fin=function(o,w)
 if gs~=1 then return end
 ok,why=o,w
 local sc=0
 if o then
  if mis==1 then sc=1000-(M.rl or 0)*2-A.t*3+(A.gear and 0 or 100)
  elseif mis==2 then sc=M.pts+max(0,200-A.t)*2
  elseif mis==3 then sc=1000-(M.lost or 0)*4-A.t
  elseif mis==4 then sc=1000-M.sk*100-abs(M.tx)*25-M.th*150-abs(M.ty-20)*1.2
  else sc=M.pts+max(0,150-A.t)*3 end
 elseif mis==2 or mis==5 then sc=M.pts*0.5 end
 sc=floor(max(0,sc)*MU[dif])
 if o then sc=max(sc,50) end
 score,nb=sc,false
 if o and sc>best[mis] then best[mis]=sc; nb=true end
 gs=2
 sT=getTime()
 arm.ail=false
 if playTone then playTone(o and 2000 or 300,200,0) end
end
local function mstep()
 if mis==1 then
  if A.gnd then
   M.msg=(A.v<3) and "FULL THROTTLE" or ((A.v<10.5) and "ACCELERATE" or "ROTATE")
  else
   if not M.rl then M.rl=A.y+100 end
   M.msg="CLIMB TO 30M"
   if A.z>=30 and A.v>=1.2*VS then fin(true,"AIRBORNE") end
  end
 elseif mis==2 then
  M.msg="GATE"; M.n=min(gi,gn)
  gstep()
  if gi>gn then fin(M.miss<=2,M.miss<=2 and "COURSE FLOWN" or "TOO MANY MISSED") end
  if A.t>240 then fin(false,"TIME UP") end
 elseif mis==3 then
  if M.ph==0 then
   M.msg="SLOW DOWN"
   if A.st then M.ph=1; M.zs=A.z; M.ok=0; M.lost=0 end
  else
   M.msg="RECOVER!"
   M.lost=max(M.lost,M.zs-A.z)
   if not A.st and A.v>=1.3*VS and abs(A.phi)<0.6 then M.ok=M.ok+0.025 else M.ok=0 end
   if M.ok>=1 then fin(true,"RECOVERED") end
  end
  if A.t>180 then fin(false,"TIME UP") end
 elseif mis==4 then
  if not A.gnd then
   M.msg=A.gear and "FLARE+LAND" or "GEAR DOWN!"
  else
   if not M.td then
    M.td=true
    if not (abs(A.x)<=7 and A.y>=-100 and A.y<=140) then fin(false,"MISSED RUNWAY") return end
    if M.th>0.35 then fin(false,"NOT ALIGNED") return end
   end
   M.msg="STOP ON RWY"
   if A.v<2.5 then fin(true,"LANDED") end
   if A.y>150 or abs(A.x)>13 then fin(false,"RUNWAY EXCURSION") end
  end
  if A.t>180 then fin(false,"TIME UP") end
 else
  M.msg="RING"; M.n=min(gi,gn)
  gstep()
  if gi>gn then fin(true,"ALL RINGS DONE") end
  if A.t>150 then fin(false,"TIME UP") end
 end
end
local function start()
 A={x=0,y=0,z=0,psi=0,th=0,phi=0,g=0,v=0,thr=0,gear=true,gnd=true,st=false,wn=false,al=0,t=0,d=0}
 M={pts=0,miss=0,msg="",ph=0}
 gn,gi,gp,ring,gr=0,1,-1,false,GW[dif]
 acc=0
 local wd=(mis==1 or mis==4) and (PI+(rnd()-0.5)) or rnd()*TAU
 wx,wy,gv=WS[dif]*sin(wd),WS[dif]*cos(wd),0
 if mis==1 then A.y=-100
 elseif mis==2 then
  A.y,A.z,A.v,A.th,A.gear,A.gnd,A.thr=-150,45,17,0.07,false,false,0.4
  gn=6
  for i=1,6 do GX[i],GY[i],GZ[i],GH[i]=GT[i*4-3],GT[i*4-2],GT[i*4-1],GT[i*4] end
 elseif mis==3 then
  A.z,A.v,A.th,A.gear,A.gnd,A.thr=250,17,0.06,false,false,0.4
 elseif mis==4 then
  A.y,A.z,A.v,A.th,A.gear,A.gnd,A.thr=-520,35,16,0.06,false,false,0.3
 else
  A.y,A.z,A.v,A.th,A.gear,A.gnd,A.thr=-120,55,17,0.07,false,false,0.4
  gn,ring,gr=8,true,GW[dif]*0.7
  local x,y,z,h=0,-120,55,0
  for i=1,8 do
   h=h+(rnd()-0.5)
   local d=170+rnd()*80
   x,y=x+sin(h)*d,y+cos(h)*d
   z=min(95,max(30,z+(rnd()-0.5)*40))
   GX[i],GY[i],GZ[i],GH[i]=x,y,z,h
  end
 end
 gs=1
end
-- screens
local function num(x,y,v) lcd.drawNumber(x,y,floor(v+0.5),SML) end
local function hud()
 lcd.drawLine(0,8,W-1,8,SOLID_P,FORCE_F)
 lcd.drawLine(0,55,W-1,55,SOLID_P,FORCE_F)
 local hw=-(wx*sin(A.psi)+wy*cos(A.psi))
 local va=A.gnd and max(0,A.v+hw) or A.v
 local vs=A.gnd and 0 or A.v*sin(A.g)
 lcd.drawText(0,0,"S",SML); num(6,0,va*3.6)
 lcd.drawText(44,0,"H",SML); num(50,0,floor(A.psi*57.3+0.5)%360)
 lcd.drawText(88,0,"A",SML); num(94,0,A.z)
 lcd.drawText(0,57,"T",SML)
 lcd.drawRectangle(6,57,21,6)
 if TH>0.05 then lcd.drawFilledRectangle(7,58,floor(19*TH),4) end
 num(30,57,TH*100)
 lcd.drawText(48,57,"V",SML); num(54,57,vs)
 lcd.drawText(74,57,A.gear and "G:DN" or "G:UP",SML)
 local m="CRUISE"
 if A.gnd then m="ROLL" elseif A.st then m="STALL" elseif A.g>0.07 then m="CLIMB" elseif A.g<-0.07 then m="DESC" end
 lcd.drawText(98,57,m,SML)
 lcd.drawLine(126,CY,126,CY-min(20,max(-20,vs*3)),SOLID_P,FORCE_F)
 if gs==1 and #M.msg>0 then
  lcd.drawFilledRectangle(0,9,#M.msg*5+22,7,ERASE_F)
  lcd.drawText(1,9,M.msg,SML)
  if M.n then num(#M.msg*5+4,9,M.n); lcd.drawText(#M.msg*5+10,9,"/",SML); num(#M.msg*5+15,9,gn) end
 end
 if mis==2 or mis==5 then
  lcd.drawFilledRectangle(70,9,30,7,ERASE_F)
  lcd.drawText(71,9,"P",SML); num(77,9,M.pts)
 end
 lcd.drawFilledRectangle(102,9,26,7,ERASE_F)
 num(110,9,A.t)
 if A.wn and not A.gnd and (getTime()%40)<25 then lcd.drawText(CX-23,24,"STALL",MID+INV) end
end
local function draw()
 if cam==3 then X0,X1,Y0,Y1=0,W-1,9,54; top()
 else
  X0,X1,Y0,Y1=0,W-1,9,54
  scene()
  if cam==1 then plane() else cockpit() end
  if gi<=gn then
   local dx,dy=GX[gi]-A.x,GY[gi]-A.y
   local fw=dx*sin(A.psi)+dy*cos(A.psi)
   local rt=dx*cos(A.psi)-dy*sin(A.psi)
   local r=(fw>1) and rt/fw or ((rt>=0) and 1 or -1)
   local x=CX+min(1,max(-1,r))*58
   ln(x,17,x-3,21); ln(x,17,x+3,21); ln(x-3,21,x+3,21)
  end
 end
 hud()
end
local function camup(dt)
 if cam==1 then
  local h=A.ch or A.psi
  h=(h+wrap(A.psi-h)*min(1,dt*3))%TAU
  A.ch=h
  setcam(A.x-sin(h)*9,A.y-cos(h)*9,max(1.5,A.z+2.4),h,-0.17+A.g*0.35,A.phi*0.35)
 elseif cam==2 then
  local k=A.st and 1 or 0
  setcam(A.x,A.y,A.z+0.5+(rnd()-0.5)*0.3*k,A.psi,A.th+(rnd()-0.5)*0.03*k,A.phi)
 end
end
local function menu(ev)
 local ey,ea=edge("ele",EL),edge("ail",AI)
 if kExit then return 1 end
 if kNext or ey<0 then cur=cur%3+1 end
 if kPrev or ey>0 then cur=(cur-2)%3+1 end
 if ea~=0 then
  if cur==1 then mis=(mis-1+ea)%5+1 elseif cur==2 then dif=(dif-1+ea)%3+1 else start() return 0 end
 end
 if kEnter and getTime()-sT>25 then
  if cur==1 then mis=mis%5+1 elseif cur==2 then dif=dif%3+1 else start() return 0 end
 end
 lcd.drawText(0,0,"PARAWING OS",INV)
 lcd.drawText(76,0,"BEST",0); lcd.drawNumber(100,0,best[mis],0)
 if not gotThr then lcd.drawText(118,0,"!",BLK+INV) end
 lcd.drawText(1,14,"MISSION",cur==1 and INV or 0); lcd.drawText(66,14,MN[mis],cur==1 and INV or 0)
 lcd.drawText(1,26,"DIFFICULTY",cur==2 and INV or 0); lcd.drawText(66,26,DN[dif],cur==2 and INV or 0)
 lcd.drawText(1,38,">>> FLY",cur==3 and INV or 0)
 lcd.drawText(1,54,"AIL< > change  ENTER",SML)
 return 0
end
local function fly(ev,dt)
 if kExit then gs=0; sT=getTime(); arm.ail=false; arm.ele=false return end
 if kEnter or kPage or kNext then cam=cam%3+1 end
 local v=getValue("sb")
 if type(v)=="number" then
  local c=(v<-300) and 1 or ((v>300) and 3 or 2)
  if cprev==nil then cprev=c elseif cprev~=c then cprev=c; cam=c end
 end
 v=getValue("sa")
 if type(v)=="number" then
  if v>300 then A.gear=true elseif v<-300 then A.gear=false end
 end
 acc=acc+dt
 local n=0
 while acc>=0.025 and n<4 and gs==1 do
  phys(0.025); mstep()
  acc=acc-0.025; n=n+1
 end
 if acc>0.1 then acc=0 end
 camup(dt)
 draw()
end
local function endscr(ev)
 local ea=edge("ail",AI)
 if kExit or ea<0 then gs=0; sT=getTime() return end
 if (kEnter and getTime()-sT>25) or ea>0 then start() return end
 draw()
 lcd.drawFilledRectangle(6,10,116,46,ERASE_F)
 lcd.drawRectangle(6,10,116,46)
 lcd.drawText(10,12,ok and "MISSION COMPLETE" or (A.cr and "CRASHED" or "MISSION FAILED"),INV)
 lcd.drawText(10,21,why,SML)
 if nb then lcd.drawText(82,21,"NEW BEST",SML+BLK) end
 lcd.drawText(10,29,"SCORE",SML); num(40,29,score)
 lcd.drawText(68,29,"BEST",SML); num(92,29,best[mis])
 lcd.drawText(10,37,"TIME",SML); num(34,37,A.t)
 lcd.drawText(68,37,"DIST",SML); num(92,37,A.d)
 lcd.drawText(10,46,"ENTER/AIL> RETRY  EXIT",SML)
end
local function init()
 A={x=0,y=0,z=0,psi=0,th=0,phi=0,g=0,v=0,thr=0,gear=true,gnd=true,st=false,wn=false,al=0,t=0,d=0}
 M={pts=0,miss=0,msg="",ph=0}
 if math.randomseed then math.randomseed(getTime()) end
 lt=getTime()
 sT=getTime()
end
local function run(ev,ts)
 local now=getTime()
 kEnter=isk(ev,EE_A,EE_B); kExit=isk(ev,EX_A,EX_B); kNext=isk(ev,EN_A,EN_B); kPrev=isk(ev,EP_A,EP_B); kPage=isk(ev,EG_A,nil)
 local dt=(now-lt)*0.01
 lt=now
 if dt>0.1 or dt<0 then dt=0.05 end
 readin()
 lcd.clear()
 if gs==0 then
  if menu(ev)==1 then return 1 end
 elseif gs==1 then fly(ev,dt)
 else endscr(ev) end
 if lcd.refresh then lcd.refresh() end
 return 0
end
return {init=init,run=run}