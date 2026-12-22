function love.conf(t)
	t.identity = "TinyLuaPhysicsPlayground"
	t.version = "11.5"
	t.console = false
	t.window.title = "TinyLuaPhysics2D - Physics Playground"
	t.window.width = 1440
	t.window.height = 900
	t.window.minwidth = 1100
	t.window.minheight = 680
	t.window.resizable = true
	t.window.vsync = 1
	t.window.highdpi = false
	t.modules.joystick = false
	t.modules.audio = false
	t.modules.sound = false
	t.modules.video = false
	t.modules.physics = false
end
