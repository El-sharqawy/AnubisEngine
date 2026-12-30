#include "Stdafx.h"
#include "AnubisEngine.h"
#include <windows.h>
#include "TerrainManagerEditor.h"
#include "ImGInterface.h"
#include "Device/VulkanRenderDevice.h"

int main(int argc, char* argv[])
{
	CAnubisEngine engine; // First Declaration of singleton

	if (!engine.Initialize(EGraphicsAPI::API_VULKAN))
	{
		printf("Failed to Initialize The Engine\n");
		return (EXIT_FAILURE);
	}

	CTerrainManagerEditor terrain_manager_editor;
	CImGInterface image_interface;
	CServiceLocator::Register(&terrain_manager_editor);
	CServiceLocator::Register(&image_interface);

	CServiceLocator::Get<CTerrainManagerEditor>().Initialize(engine.GetTerrainManager());

	auto& windowMgr = CServiceLocator::Get<CWindowManager>();

	bool bKeyF5Pressed = false;

	while (engine.IsRunning())
	{
		auto& timer = CServiceLocator::Get<CTimerManager>();
		auto& window = CServiceLocator::Get<CWindowManager>();

		timer.Update();
		float dt = timer.GetDeltaTimeF();

		// if OS says the window should close, request shutdown
		if (window.ShouldClose())
		{
			engine.RequestShutdown();
		}

		if (glfwGetKey(windowMgr.GetGLFWWindow(), GLFW_KEY_F5))
		{
			if (!bKeyF5Pressed)
			{
				syslog("Test");
				CServiceLocator::Get<CTerrainManagerEditor>().SetNewMapName("AnubisMap");
				CServiceLocator::Get<CTerrainManagerEditor>().SetNewMapSize(1, 1);
				if (!CServiceLocator::Get<CTerrainManagerEditor>().CreateNewMap())
				{
					syserr("failed to create new map");
				}
				bKeyF5Pressed = true;
			}
		}


		engine.Tick(dt);

		// Render TerrainsManagerEditor
		CServiceLocator::Get<CTerrainManagerEditor>().Update(dt);
		CServiceLocator::Get<CTerrainManagerEditor>().Render();
		// Render ImgUI
	}

	CServiceLocator::Get<CTerrainManagerEditor>().Destroy();

	engine.Destroy();

	return (EXIT_SUCCESS);
}