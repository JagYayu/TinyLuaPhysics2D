-- Direct API checks, without legacy adapters.
local T = ...
local W, M, E = TLP2D.World, TLP2D.Material, TLP2D.Event
local dt = 1/60
M.register("Unit",1,0,0,0,M.FrictionCombine.Average,0,0)
local function body(w, kind, x, y, r, h)
	local b = W["create"..kind.."Body"](w)
	W.setBodyPosition(w,b,x,y)
	local c = W.createCollider(w)
	if h then W.setColliderShapeRectangle(w,c,r,h) else W.setColliderShapeCircle(w,c,r or 0.5) end
	W.setColliderMaterial(w,c,"Unit")
	W.setColliderBody(w,c,b)
	return b,c
end

T.test("interval assertions reject non-finite results", function()
	T.assertError(function() T.assertBetween(0/0,0,1) end)
	T.assertError(function() T.assertBetween(math.huge,0,math.huge) end)
	T.assertBetween(1,0,1)
end)

T.test("snapshots cannot write excluded owners with serializable children", function()
	local w=W.create()
	local b,c=body(w,"Dynamic",0,0)
	W.setBodySerializable(w,b,false)
	T.assertError(function() W.serialize(w) end)
	W.serialize(w,4)
	W.setColliderSerializable(w,c,false)
	local t=W.createTrigger(w)
	W.setTriggerBody(w,t,b)
	T.assertError(function() W.serialize(w) end)
	W.setTriggerSerializable(w,t,false)
	W.deserialize(w,W.serialize(w))
	T.assertFalse(W.hasBody(w,b))
	W.destroy(w)
end)

T.test("OO snapshot restores wrappers and invalidates only replaced sections",function()
	local w=TLP2D.WorldObject.new()
	local b=w:newDynamicBody()
	w:newCollider(b):setShapeCircle(1)
	w:newTrigger(b):setShapeCircle(1)
	w:createJoint(TLP2D.Joint.Type.Distance,b,nil,{anchor2X=1,anchor2Y=0})
	T.assertEqual(w:deserialize(w:serialize(1)),1)
	T.assertTrue(b:exists())
	T.assertEqual(w:deserialize(w:serialize()),31)
	T.assertFalse(b:exists())
	for _,key in ipairs({"Bodies","Colliders","Triggers","Joints"}) do
		local n=0
		for _,object in w["iterate"..key](w) do
			n=n+1
			T.assertTrue(object:exists())
		end
		T.assertEqual(n,1,key)
	end
	w:delete()
end)

for _,mode in ipairs({"hybrid","hash","tree"}) do
	T.test(mode.." ray queries reflect edits immediately and deduplicate fallback",function()
		local w=W.create({gridSize=2})
		W.setBroadphase(w,mode)
		local b,c=body(w,"Dynamic",0,0)
		W.setBodyPosition(w,b,101,0)
		T.assertTrue(W.testRay(w,99,0,1,0,4))
		T.assertFalse(W.testRay(w,-1,0,1,0,2))
		local ids=W.castRay(w,99,0,1,0)
		T.assertEqual(#ids,1)
		T.assertEqual(ids[1],c)
		T.assertEqual(#W.castRayHits(w,99,0,1,0),1)
		W.destroy(w)
	end)
end

T.test("ray boundary and zero-length cases",function()
	local w=W.create({gridSize=1,maximumCells=4})
	body(w,"Static",0,0,0.1)
	for distance=3,5 do T.assertTrue(W.testRay(w,0,0,1,0,distance)) end
	local hit,d,f=W.castRayClosest(w,0,0,1,0,0)
	T.assertTrue(hit)
	T.assertEqual(d,0)
	T.assertEqual(f,0)
	T.assertEqual(W.castRayHits(w,0,0,1,0,0)[1].fraction,0)
	T.assertFalse(W.castRayToPoint(w,0,0,0,0))
	W.destroy(w)
end)

T.test("rejected broadphase and shape changes preserve geometry and queries",function()
	local w=W.create({gridSize=1,maximumCells=4})
	local b,c=body(w,"Static",0,0,0.1)
	T.assertError(function() W.setColliderShapeRectangle(w,c,10,1) end)
	T.assertEqual(W.getColliderShape(w,c),TLP2D.Shape.Type.Circle)
	W.setBroadphase(w,"tree")
	W.setColliderShapeRectangle(w,c,10,1)
	T.assertError(function() W.setBroadphase(w,"hash") end)
	T.assertEqual(W.getBroadphase(w),"tree")
	T.assertTrue(W.testRay(w,0,0,1,0,0.25))
	W.destroy(w)
end)

T.test("rejected body edits preserve valid hash placement",function()
	local w=W.create({gridSize=1,maximumCells=4})
	local b=body(w,"Static",1.5,0.5,2.8,0.1)
	T.assertError(function() W.setBodyPosition(w,b,1.5,1) end)
	T.assertError(function() W.changeBodyPosition(w,b,0,0.5) end)
	T.assertError(function() W.setBodyRotation(w,b,math.pi/4) end)
	T.assertError(function() W.changeBodyRotation(w,b,math.pi/4) end)
	T.assertNear(select(2,W.getBodyPosition(w,b)),0.5)
	T.assertNear(W.getBodyRotation(w,b),0)
	T.assertTrue(W.testRay(w,0,0.5,1,0,0.25))
	W.step(w,dt)
	W.destroy(w)
end)

T.test("shape validation rejects star polygons",function()
	local w=W.create()
	local c=W.createCollider(w)
	local star={}
	for i=0,4 do star[#star+1]={math.cos(i*4*math.pi/5),math.sin(i*4*math.pi/5)} end
	T.assertError(function() W.setColliderShapePolygon(w,c,star) end)
	W.destroy(w)
end)

T.test("settings-only restore disabling sleep wakes existing bodies",function()
	local w,src=W.create(),W.create()
	local a=body(w,"Dynamic",0,5,1,1)
	W.sleepBody(w,a)
	W.setGravity(src,0,-10)
	W.setSleepingEnabled(src,false)
	W.deserialize(w,W.serialize(src,1))
	W.step(w,dt)
	T.assertTrue(W.isBodyAwake(w,a))
	T.assertTrue(select(2,W.getBodyPosition(w,a))<5)
	W.destroy(src)
	W.destroy(w)
end)

T.test("queued transitions respect time order including reentrant callbacks",function()
	local w=W.create()
	local b=body(w,"Dynamic",0,0)
	local events={}
	E.bodyAwake=function() events[#events+1]="awake" end
	E.bodySleep=function()
		events[#events+1]="sleep"
		if #events==3 then W.wakeBody(w,b) end
	end
	W.sleepBody(w,b)
	W.wakeBody(w,b)
	W.sleepBody(w,b)
	W.step(w,dt)
	E.bodyAwake,E.bodySleep=nil,nil
	T.assertEqual(table.concat(events,","),"sleep,awake,sleep,awake")
	W.destroy(w)
end)

T.test("unrelated mask change preserves contact lifecycle",function()
	local w=W.create()
	body(w,"Static",0,0)
	body(w,"Dynamic",0,0.998)
	local _,c=body(w,"Dynamic",100,0)
	local history={}
	E.colliderBegin=function() history[#history+1]="begin" end
	E.collider=function() history[#history+1]="stay" end
	E.colliderEnd=function() history[#history+1]="end" end
	W.step(w,dt)
	W.setColliderLayerMask(w,c,1)
	W.step(w,dt)
	E.colliderBegin,E.collider,E.colliderEnd=nil,nil,nil
	T.assertEqual(table.concat(history,","),"begin,stay")
	W.destroy(w)
end)

for _,action in ipairs({"mask","destroy","shape"}) do
	T.test("localized support edit: "..action,function()
		local w=W.create()
		W.setGravity(w,0,-10)
		body(w,"Static",0,-0.5,10,1)
		local _,c=body(w,"Dynamic",0,0.5,1,1)
		local top=body(w,"Dynamic",0,1.5,1,1)
		local far=body(w,"Dynamic",100,0,1,1)
		local _,fc=body(w,"Static",100,-0.5,10,1)
		for i=1,300 do W.step(w,dt) end
		T.assertFalse(W.isBodyAwake(w,top))
		if action=="shape" then
			W.setColliderShapeRectangle(w,fc,9,1)
			T.assertFalse(W.isBodyAwake(w,top))
		else
			if action=="mask" then W.setColliderLayerMask(w,c,0) else W.destroyCollider(w,c) end
			T.assertFalse(W.isBodyAwake(w,far))
			for i=1,60 do W.step(w,dt) end
			T.assertNear(select(2,W.getBodyPosition(w,top)),0.5,0.03)
			T.assertEqual(W.getContactCount(w),2)
		end
		W.destroy(w)
	end)
end

T.test("CCD respects joint suppression",function()
	local w=W.create()
	local a=body(w,"Dynamic",-10,0)
	local b=body(w,"Static",0,0)
	W.createJoint(w,TLP2D.Joint.Type.Distance,a,b,{minLength=0,maxLength=30,collideConnected=false})
	W.setBodyCCD(w,a,true)
	W.setBodyVelocity(w,a,1200,0)
	W.step(w,dt)
	T.assertNear(W.getBodyPosition(w,a),10,0.001)
	W.destroy(w)
end)

T.test("one CCD mover detects a crossing dynamic trajectory",function()
	local w=W.create({gridSize=1})
	local a=body(w,"Dynamic",-10,0)
	local b=body(w,"Dynamic",0,-10)
	W.setBodyCCD(w,a,true)
	W.setBodyVelocity(w,a,1200,0)
	W.setBodyVelocity(w,b,0,1200)
	W.step(w,dt)
	T.assertTrue(W.getBodyPosition(w,a)<0)
	T.assertEqual(W.getContactCount(w),1)
	W.destroy(w)
end)

T.test("fixed-step hook consumes inputs only on real steps",function()
	local w=W.create()
	local b=body(w,"Dynamic",0,0,1,1)
	W.setFixedStep(w,dt,4)
	W.setSubSteps(w,2)
	local calls=0
	local function push(id,seconds)
		T.assertEqual(id,w)
		T.assertNear(seconds,dt)
		calls=calls+1
		W.applyForce(id,b,60,0)
	end
	T.assertEqual(W.tick(w,dt/2,push),0)
	T.assertEqual(calls,0)
	T.assertEqual(W.tick(w,dt*2,push),2)
	T.assertEqual(calls,2)
	T.assertNear(W.getBodyVelocity(w,b),2,1e-6)
	W.setFixedStep(w,nil)
	T.assertEqual(W.tick(w,dt,push),1)
	T.assertEqual(calls,3)
	T.assertNear(W.getBodyVelocity(w,b),3,1e-6)
	W.destroy(w)
end)

T.test("event forces survive the last substep and a zero-step tick",function()
	local w=W.create()
	local a=body(w,"Dynamic",0,0,1,1)
	local tr=W.createTrigger(w)
	W.setTriggerShapeCircle(w,tr,2)
	W.setTriggerBody(w,tr,W.createStaticBody(w))
	W.setFixedStep(w,dt,4)
	E.triggerBegin=function() W.applyForce(w,a,60,0) end
	W.step(w,dt)
	E.triggerBegin=nil
	T.assertEqual(W.tick(w,dt/2),0)
	T.assertNear(W.getBodyForce(w,a),60)
	T.assertEqual(W.tick(w,dt/2),1)
	T.assertNear(W.getBodyVelocity(w,a),1,1e-6)
	T.assertNear(W.getBodyForce(w,a),0)
	W.destroy(w)
end)

T.test("collision filter rejects sweeps and contacts, nil restores masks",function()
	local w=W.create()
	local a,c=body(w,"Dynamic",-10,0)
	local _,other=body(w,"Static",0,0)
	W.setBodyCCD(w,a,true)
	W.setBodyVelocity(w,a,1200,0)
	W.setCollisionFilter(w,function(id,kind) T.assertEqual(id,w) T.assertEqual(kind,"collider") return false end)
	W.step(w,dt)
	T.assertNear(W.getBodyPosition(w,a),10,0.001)
	W.setBodyVelocity(w,a,0,0)
	W.setBodyPosition(w,a,0,0)
	W.step(w,dt)
	T.assertEqual(W.getContactCount(w),0)
	W.setColliderLayerMask(w,c,1)
	W.setColliderLayerMask(w,other,2)
	W.setCollisionFilter(w,function() return nil end)
	W.step(w,dt)
	T.assertEqual(W.getContactCount(w),0)
	W.setCollisionFilter(w,function() return true end)
	W.step(w,dt)
	T.assertEqual(W.getContactCount(w),1)
	W.setCollisionFilter(w,nil)
	W.step(w,dt)
	T.assertEqual(W.getContactCount(w),0)
	W.destroy(w)
end)

T.test("all-hit queries shrink, preserve output prefixes and sort large sets",function()
	local w=W.create()
	local ids={}
	for i=128,1,-1 do
		local _,c=body(w,"Static",2*i,0)
		ids[i]=c
	end
	local raw=W.castRay(w,0,0,1,0,260,nil,true,false,{0})
	local full=W.castRayHits(w,0,0,1,0,260)
	T.assertEqual(#raw,129)
	T.assertEqual(#full,128)
	for i=1,128 do
		T.assertEqual(raw[i+1],ids[i])
		T.assertEqual(full[i].id,ids[i])
		T.assertNear(full[i].distance,2*i-0.5,1e-6)
	end
	T.assertEqual(#W.castRay(w,0,0,1,0,3),1)
	W.destroy(w)
end)

T.test("many swept movers include a lower-ID unmarked crossing",function()
	for _,mode in ipairs({"tree","hash","hybrid"}) do
		local w=W.create({gridSize=2})
		W.setBroadphase(w,mode)
		local first=body(w,"Dynamic",0,-10)
		W.setBodyVelocity(w,first,0,1200)
		for i=1,48 do
			local filler=body(w,"Dynamic",i*4,50)
			W.setBodyVelocity(w,filler,0,-1200)
			W.setBodyCCD(w,filler,true)
		end
		local last=body(w,"Dynamic",-10,0)
		W.setBodyCCD(w,last,true)
		W.setBodyVelocity(w,last,1200,0)
		W.step(w,dt)
		T.assertEqual(W.getContactCount(w),1)
		T.assertTrue(W.getBodyPosition(w,last)<0)
		T.assertTrue(select(2,W.getBodyPosition(w,first))<0)
		W.destroy(w)
	end
end)

T.test("pose and bounds iterators mirror scalar reads through edits and restore",function()
	local object=TLP2D.WorldObject.new()
	local w=object:getID()
	for _ in object:iterateBodyPoses() do error("new world has bodies") end
	for _ in object:iterateColliderBounds() do error("new world has colliders") end
	local discarded=W.createCollider(w)
	local a,box=body(w,"Dynamic",3,4,2,1)
	local b,circle=body(w,"Static",-4,-3,0.5)
	W.destroyCollider(w,discarded)
	local loose=W.createCollider(w)
	W.setColliderShapeCircle(w,loose,1)
	local empty=W.createCollider(w)
	W.setColliderBody(w,empty,b)
	local function check()
		local bodies,colliders={},{}
		for i,id in W.iterateBodyIDs(w) do bodies[i]=id end
		for i,id in W.iterateColliderIDs(w) do colliders[i]=id end
		local seen=0
		for i,id,x,y,r,kind in object:iterateBodyPoses() do
			seen=seen+1
			T.assertEqual(i,seen)
			T.assertEqual(id,bodies[i])
			local ex,ey=W.getBodyPosition(w,id)
			T.assertNear(x,ex)
			T.assertNear(y,ey)
			T.assertNear(r,W.getBodyRotation(w,id))
			T.assertEqual(kind,W.getBodyType(w,id))
		end
		T.assertEqual(seen,#bodies)
		seen=0
		for i,id,x0,y0,x1,y1,owner,kind,shape,r in object:iterateColliderBounds() do
			seen=seen+1
			T.assertEqual(i,seen)
			T.assertEqual(id,colliders[i])
			T.assertEqual(owner,W.getColliderBody(w,id))
			T.assertEqual(shape,W.getColliderShape(w,id))
			T.assertEqual(kind,owner and W.getBodyType(w,owner))
			local left,bottom,right,top=W.getColliderAABB(w,id)
			T.assertNear(x0,left)
			T.assertNear(x1,right)
			T.assertNear(y0,bottom)
			T.assertNear(y1,top)
			if owner and shape~=TLP2D.Shape.Type.None then
				T.assertNear(r,W.getBodyRotation(w,owner)+W.getColliderLocalRotation(w,id))
			else
				T.assertNear(r,0)
			end
		end
		T.assertEqual(seen,#colliders)
	end
	check()
	W.setBodyRotation(w,a,0.7)
	W.setColliderLocalRotation(w,box,-0.3)
	W.setColliderLocalPosition(w,box,1,2)
	W.setBodyRotation(w,b,0.4)
	W.setColliderLocalRotation(w,circle,0.5)
	check()
	W.setColliderBody(w,loose,a)
	W.setColliderMaterial(w,loose,"Unit")
	W.destroyCollider(w,empty)
	W.step(w,dt)
	check()
	object:deserialize(object:serialize())
	check()
	object:delete()
	T.assertError(function() W.iterateBodyPoses(w) end)
	T.assertError(function() W.iterateColliderBounds(w) end)
end)

T.test("active collider pairs reach the discrete filter once per substep",function()
	for _,mode in ipairs({"hash","tree","hybrid"}) do
		local w=W.create({gridSize=2})
		W.setBroadphase(w,mode)
		local a,c1=body(w,"Dynamic",0,0)
		local b,c2=body(w,"Dynamic",0.7,0)
		local calls,allow=0,false
		W.setCollisionFilter(w,function(id,kind,first,second)
			T.assertEqual(id,w)
			T.assertEqual(kind,"collider")
			T.assertEqual(first,c1)
			T.assertEqual(second,c2)
			calls=calls+1
			return allow
		end)
		W.step(w,dt)
		T.assertEqual(calls,1)
		T.assertEqual(W.getContactCount(w),0)
		allow=true
		W.step(w,dt)
		T.assertEqual(calls,2)
		T.assertEqual(W.getContactCount(w),1)
		W.sleepBody(w,a)
		W.setBodyVelocity(w,b,-0.1,0)
		W.step(w,dt)
		T.assertEqual(calls,3)
		T.assertEqual(W.getContactCount(w),1)
		W.destroy(w)
	end
end)

M.register("Grip",1,0,0.5,0.5,M.FrictionCombine.Average,0,0)
for _,shape in ipairs({"circle","box"}) do
	T.test(shape.." releases cached friction when the wall stops pushing",function()
		local w=W.create()
		W.setGravity(w,0,0)
		W.setVelocityIterations(w,24)
		local box=shape=="box"
		local b,c=body(w,"Dynamic",-0.5,0,box and 1 or 0.5,box and 1)
		local _,wall=body(w,"Static",1,0,2,8)
		W.setColliderMaterial(w,c,"Grip")
		W.setColliderMaterial(w,wall,"Grip")
		W.setBodyVelocity(w,b,3.75,-7.5)
		W.step(w,dt)
		local hit=W.getContacts(w)[1]
		T.assertTrue(math.abs(hit.points[1].tangentImpulse)>0)
		local _,vy=W.getBodyVelocity(w,b)
		local spin=W.getBodyAngularVelocity(w,b)
		-- The same features still touch, but there is no load on the wall.
		W.step(w,dt)
		local resting=W.getContacts(w)[1]
		T.assertEqual(resting.pointCount,box and 2 or 1)
		for _,p in ipairs(resting.points) do
			T.assertNear(p.normalImpulse,0,1e-8)
			T.assertNear(p.tangentImpulse,0,1e-8)
		end
		local _,after=W.getBodyVelocity(w,b)
		T.assertNear(after,vy,1e-8)
		T.assertNear(W.getBodyAngularVelocity(w,b),spin,1e-8)
		W.destroy(w)
	end)
end

T.test("a rolling ball can hop at a Grid corner without accelerating up the wall",function()
	for _,material in ipairs({"Plastic","Wood"}) do
		local w=W.create()
		W.setGravity(w,0,-9.81)
		W.setVelocityIterations(w,8)
		W.setPositionIterations(w,4)
		local _,grid=body(w,"Static",0,4,4,4)
		W.setColliderShapeGrid(w,grid,4,4,2,2,{false,true,true,true})
		W.setColliderMaterial(w,grid,"Stone")
		local r=material=="Plastic" and 0.55 or 0.4
		local ball,c=body(w,"Dynamic",-r-0.17,4+r-0.005,r)
		W.setColliderMaterial(w,c,material)
		W.setBodyVelocity(w,ball,8,0)
		W.setBodyAngularVelocity(w,ball,-8)
		for i=1,60 do
			W.step(w,dt)
			if i==2 then T.assertNear(W.getContacts(w)[1].normalX,-1,1e-8) end
			local _,y=W.getBodyPosition(w,ball)
			T.assertBetween(y,4+r-0.05,4+r+0.3,material)
		end
		W.destroy(w)
	end
end)

T.test("replacing a grid contact clears old IDs, cell features and impulses",function()
	local w=W.create()
	local _,grid=body(w,"Static",0,0,2,2)
	W.setColliderShapeGrid(w,grid,2,2,1,1,{true})
	local ball=body(w,"Dynamic",0,1.35)
	W.setBodyVelocity(w,ball,0,-2)
	local events={}
	E.colliderBegin=function(_,_,first,_,second)
		events[#events+1]="+"..first.."/"..second
	end
	E.colliderEnd=function(_,_,first,_,second)
		events[#events+1]="-"..first.."/"..second
	end
	W.step(w,dt)
	local saved=W.getContacts(w)[1]
	T.assertTrue(saved.points[1].gridCellA>0)
	T.assertTrue(saved.points[1].normalImpulse>0)
	W.setBodyPosition(w,ball,0,8)
	W.step(w,dt)
	T.assertEqual(W.getContactCount(w),0)
	local x,c=body(w,"Static",10,0)
	local y,d=body(w,"Dynamic",10.9,0)
	W.step(w,dt)
	E.colliderBegin,E.colliderEnd=nil,nil
	T.assertEqual(table.concat(events,","),"+1/2,-1/2,+3/4")
	local current=W.getContacts(w)[1]
	T.assertEqual(current.bodyID1,x)
	T.assertEqual(current.bodyID2,y)
	T.assertEqual(current.colliderID1,c)
	T.assertEqual(current.colliderID2,d)
	T.assertEqual(current.pointCount,1)
	local point=current.points[1]
	T.assertEqual(point.gridCellA+point.gridCellB+point.gridLocal,0)
	T.assertNear(point.normalImpulse,0,1e-9)
	T.assertNear(point.tangentImpulse,0,1e-9)
	T.assertTrue(saved.points[1].gridCellA>0)
	W.destroy(w)
end)

T.test("distant occupants of a hash cell do not reach the discrete filter",function()
	local w=W.create({gridSize=10})
	W.setBroadphase(w,"hash")
	local a=body(w,"Dynamic",1,1)
	body(w,"Static",7,1)
	local calls=0
	W.setCollisionFilter(w,function() calls=calls+1 return true end)
	W.step(w,dt)
	T.assertEqual(calls,0)
	W.setBodyPosition(w,a,6.5,1)
	W.step(w,dt)
	T.assertEqual(calls,1)
	T.assertEqual(W.getContactCount(w),1)
	W.destroy(w)
end)

T.test("large batches can leave and re-enter contact without leaking pair state",function()
	local w=W.create({gridSize=2})
	W.setGravity(w,0,0)
	local count,balls=144,{}
	local _,floor=body(w,"Static",0,-0.5,count*3,1)
	for i=1,count do balls[i]=body(w,"Dynamic",(i-(count+1)*0.5)*2,1) end
	local begins,ends=0,0
	E.colliderBegin=function() begins=begins+1 end
	E.colliderEnd=function() ends=ends+1 end
	for pass=1,3 do
		for _,id in ipairs(balls) do
			local _,y=W.getBodyPosition(w,id)
			W.setBodyVelocity(w,id,0,(0.4-y)/dt)
		end
		W.step(w,dt)
		T.assertEqual(W.getContactCount(w),count)
		local seen={}
		for _,c in ipairs(W.getContacts(w)) do
			T.assertEqual(c.colliderID1,floor)
			T.assertTrue(not seen[c.bodyID2])
			seen[c.bodyID2]=true
			T.assertEqual(c.pointCount,1)
			T.assertTrue(c.points[1].normalImpulse>0)
		end
		for _,id in ipairs(balls) do
			T.assertTrue(seen[id])
			W.setBodyVelocity(w,id,0,60)
		end
		W.step(w,dt)
		T.assertEqual(W.getContactCount(w),0)
	end
	E.colliderBegin,E.colliderEnd=nil,nil
	T.assertEqual(begins,3*count)
	T.assertEqual(ends,3*count)
	W.destroy(w)
end)

T.test("material ID reuse invalidates mass cache",function()
	local w=W.create()
	local b,c=body(w,"Dynamic",0,0,1,1)
	W.setColliderMaterial(w,c,"Glass")
	T.assertNear(W.getBodyMass(w,b),2.5)
	M.reset(true)
	T.assertError(function() W.getBodyMass(w,b) end)
	M.register("Reused",7,0,0,0,M.FrictionCombine.Average,0,0)
	W.step(w,dt)
	T.assertNear(W.getBodyMass(w,b),7)
	W.destroy(w)
	M.reset()
end)
