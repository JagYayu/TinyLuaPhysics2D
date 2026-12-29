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
