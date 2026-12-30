#include "Stdafx.h"
#include "ImGInterface.h"
#include "backends/imgui_impl_glfw.h"
#include "backends/imgui_impl_opengl3.h"
#include "backends/imgui_impl_vulkan.h"
#include "ImGuiFileDialog.h"

#include "Core/Include/Logging/LogManager.h"
#include "Core/Include/Window/WindowManager.h"
#include "Core/Include/ServiceLocator.h"
#include "TerrainManagerEditor.h"
#include "API/RenderDevice.h"
#include "Device/VulkanRenderDevice.h"
#include "Vulkan/VulkanSwapchain.h"

#if defined(_WIN64)
#undef min
#undef max
#undef minmax
#endif

#define ENGINE_VERSION "Anubis Engine v1.0.0"

/**
 * @brief Initializes Variables and ImGui context and configures settings.
 *
 * Sets up ImGui with default configurations, styles, and
 * platform/renderer bindings for OpenGL and GLFW.
 */
void CImGInterface::Initialize(EGraphicsAPI graphicsAPI)
{
	m_bShowDemoWindow = false;
	m_bShadersDirty = true;
	m_bTexturesDirty = true;

	m_eGraphicsAPI = graphicsAPI;
	InitializeImGui();
}

/**
 * @brief Initializes the ImGui context and configures settings.
 *
 * This function sets up the ImGui library by creating a new context,
 * configuring input options, applying a dark style, and initializing
 * platform and renderer bindings for OpenGL and GLFW.
 */
void CImGInterface::InitializeImGui()
{
	// Setup Dear ImGui context
	IMGUI_CHECKVERSION();
	ImGui::CreateContext();

	ImGuiIO& io = ImGui::GetIO(); (void)io;
	io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;     // Enable Keyboard Controls
	//io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;         // Enable Docking
	//io.ConfigFlags |= ImGuiConfigFlags_ViewportsEnable;       // Enable Multi-Viewport / Platform Windows

	// Setup Dear ImGui style
	ImGui::StyleColorsDark(); // Could be Light Too

	// When viewports are enabled we tweak WindowRounding/WindowBg so platform windows can look identical to regular ones.
	ImGuiStyle& style = ImGui::GetStyle();

	ImGui::GetStyle().FramePadding = ImVec2(8, 6); // Padding for menu items
	style.FramePadding = ImVec2(8, 6); // permanent global change, no push/pop

	auto& windowMgr = CServiceLocator::Get<CWindowManager>();
	GLFWwindow* pWindow = windowMgr.GetGLFWWindow();

	switch (m_eGraphicsAPI)
	{
	case EGraphicsAPI::API_OPENGL:
		ImGui_ImplGlfw_InitForOpenGL(pWindow, true);
		ImGui_ImplOpenGL3_Init("#version 130");
		break;

	case EGraphicsAPI::API_VULKAN:
		ImGui_ImplGlfw_InitForVulkan(pWindow, true);

	default:
		break;
	}
}

/**
 * @brief Cleans up ImGui resources.
 *
 * Shuts down ImGui and releases all allocated resources.
 */
void CImGInterface::Destroy()
{
	// Check if the ImGui context exists before attempting to destroy it.
	// If the context is null, it means we have already shut down.
	if (ImGui::GetCurrentContext() == nullptr)
	{
		return;
	}

	ImGui_ImplOpenGL3_Shutdown();
	ImGui_ImplGlfw_Shutdown();
	ImGui::DestroyContext();
}

 /**
  * @brief Starts a new ImGui frame.
  *
  * Prepares ImGui for rendering a new frame by setting up
  * necessary state and calling ImGui's NewFrame functions and
  * Finalizes the ImGui frame and issues draw calls to render
  * the GUI elements to the screen.
  */
void CImGInterface::Render()
{
	ImGui_ImplOpenGL3_NewFrame();
	ImGui_ImplGlfw_NewFrame();
	ImGui::NewFrame();

	if (m_bShowDemoWindow)
	{
		ImGui::ShowDemoWindow(&m_bShowDemoWindow);
	}

	RenderMainMenuBar();
	RenderEngineMainUI();

	// Rendering
	ImGui::Render();
	ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

	// Update and Render additional Platform Windows
	ImGuiIO& io = ImGui::GetIO(); (void)io;
	/*if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable)
	{
		GLFWwindow* backup_current_context = glfwGetCurrentContext();
		ImGui::UpdatePlatformWindows();
		ImGui::RenderPlatformWindowsDefault();
		glfwMakeContextCurrent(backup_current_context);
	}*/
}

/**
 * @brief Renders the main menu bar.
 *
 * Creates and displays the main menu bar with options
 * such as File, Edit, and View.
 */
void CImGInterface::RenderMainMenuBar()
{
	auto& windowMgr = CServiceLocator::Get<CWindowManager>();

	if (ImGui::BeginMainMenuBar())
	{
		if (ImGui::BeginMenu("File"))
		{
			if (ImGui::MenuItem("New Project"))
			{
				/* Action */
			}

			if (ImGui::MenuItem("Open...", "Ctrl+O"))
			{
				/* Action */
			}

			ImGui::Separator();

			if (ImGui::MenuItem("Exit", "Alt+F4"))
			{
				glfwSetWindowShouldClose(windowMgr.GetGLFWWindow(), true);
			}

			ImGui::EndMenu();
		}

		if (ImGui::BeginMenu("Edit"))
		{
			if (ImGui::MenuItem("Undo", "Ctrl+Z"))
			{
				/* Action */
			}
			if (ImGui::MenuItem("Redo", "Ctrl+Y", false, false))
			{
				// Disabled
			}
			ImGui::EndMenu();
		}

		ImGui::EndMainMenuBar();
	}
}

/**
 * @brief Renders the main engine UI panels.
 *
 * Displays various engine-related UI components,
 * including data, shaders, and textures panels.
 */
void CImGInterface::RenderEngineMainUI()
{
	ImGui::Begin("Terrain Tools");
	if (ImGui::BeginTabBar("##MainEditorTabs", ImGuiTabBarFlags_None))
	{
		if (ImGui::BeginTabItem("Engine"))
		{
			RenderEngineDataUI();
			ImGui::EndTabItem();
		}

		if (ImGui::BeginTabItem("Terrain Height"))
		{
			RenderTerrainHeightUI();
			ImGui::EndTabItem();
		}

		if (ImGui::BeginTabItem("Terrain Materials"))
		{
			RenderTerrainMaterialsUI();
			ImGui::EndTabItem();
		}

		ImGui::EndTabBar();
	}

	ImGui::NewLine();
	ImGui::Text("Application average %.3f ms/frame (%.1f FPS)", 1000.0f / ImGui::GetIO().Framerate, ImGui::GetIO().Framerate);
	ImGui::End();
}

/**
 * @brief Renders the engine data UI panel.
 *
 * Displays information about the engine version,
 * build date, and build time.
 */
void CImGInterface::RenderEngineDataUI()
{
	ImGui::Text("Engine Version: %s", ENGINE_VERSION);
	ImGui::Text("Build Date: %s", __DATE__);
	ImGui::Text("Build Time: %s", __TIME__);
	ImGui::Separator();

	static CTerrainManagerEditor& terrainMgr = CServiceLocator::Get<CTerrainManagerEditor>();
	static bool showCreateMapPopup = false;
	static bool showLoadMapPopup = false;
	static bool showSaveMapPopup = false;

	ImVec2 buttonSize(125, 25);

	// "New Map" button to open the popup
	if (ImGui::Button("New Map", buttonSize))
	{
		showCreateMapPopup = true;
		ImGui::OpenPopup("Create New Map");
	}
	RenderCreateNewMapPopUP(showCreateMapPopup);

	ImGui::SameLine();
	// "Load Map" button to load map with popup
	if (ImGui::Button("Load Map", buttonSize))
	{
		showLoadMapPopup = true;
		ImGui::OpenPopup("Load New Map");
	}
	RenderLoadMapPopUP(showLoadMapPopup);

	ImGui::SameLine();
	// "Save Map" button to save map with popup
	if (ImGui::Button("Save Map", buttonSize))
	{
		terrainMgr.SaveMap();
	}
}

void CImGInterface::RenderCreateNewMapPopUP(bool& showPopup)
{
	static CTerrainManagerEditor& terrainMgr = CServiceLocator::Get<CTerrainManagerEditor>();

	// Always center the popup when appearing
	ImVec2 center = ImGui::GetMainViewport()->GetCenter();
	ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));

	if (ImGui::BeginPopupModal("Create New Map", &showPopup,
		ImGuiWindowFlags_AlwaysAutoResize))
	{
		ImGui::TextWrapped("Create a new terrain map. Map name must be unique.");

		static char m_strName[256] = "anubis_engine_map";
		static GLint iMapSizeX = 1;
		static GLint iMapSizeZ = 1;

		ImGui::InputText("Map Name", m_strName, IM_ARRAYSIZE(m_strName));
		ImGui::InputInt("Map X Size", &iMapSizeX);
		ImGui::InputInt("Map Z Size", &iMapSizeZ);

		// Clamp values to valid range
		iMapSizeX = std::clamp(iMapSizeX, 1, 256);
		iMapSizeZ = std::clamp(iMapSizeZ, 1, 256);

		ImGui::Separator();

		bool isInvalid = false;
		if (strlen(m_strName) == 0)
		{
			ImGui::TextColored(ImVec4(1, 0, 0, 1), "Map name cannot be empty!");
			isInvalid = true;
		}

		// Proper scoped disabled region
		ImGui::BeginDisabled(isInvalid);

		// Create button - no need for && isValid here
		if (ImGui::Button("Create", ImVec2(120, 0)))
		{
			terrainMgr.SetNewMapName(m_strName);
			terrainMgr.SetNewMapSize(iMapSizeX, iMapSizeZ);

			if (terrainMgr.CreateNewMap())
			{
				showPopup = false;
				ImGui::CloseCurrentPopup();
			}
			else
			{
				syserr("Failed to Create Map {}", m_strName);
			}
		}

		// End disabled region if we started it
		ImGui::EndDisabled();

		// Handle Enter key - only when valid
		if (ImGui::IsKeyPressed(ImGuiKey_Enter))
		{
			terrainMgr.SetNewMapName(m_strName);
			terrainMgr.SetNewMapSize(iMapSizeX, iMapSizeZ);

			if (terrainMgr.CreateNewMap())
			{
				showPopup = false;
				ImGui::CloseCurrentPopup();
			}
			else
			{
				syserr("Failed to Create Map {}", m_strName);
			}
		}

		ImGui::SameLine();
		if (ImGui::Button("Cancel", ImVec2(120, 0)))
		{
			showPopup = false;
			ImGui::CloseCurrentPopup();
		}

		ImGui::EndPopup();
	}
}

void CImGInterface::RenderLoadMapPopUP(bool& showPopup)
{
	static CTerrainManagerEditor& terrainMgr = CServiceLocator::Get<CTerrainManagerEditor>();

	// Always center the popup when appearing
	ImVec2 center = ImGui::GetMainViewport()->GetCenter();
	ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));

	if (ImGui::BeginPopupModal("Load New Map", &showPopup,
		ImGuiWindowFlags_AlwaysAutoResize))
	{
		ImGui::TextWrapped("Load Map. write it's name in the text box");

		static char m_strName[256] = "anubis_engine_map";

		ImGui::InputText("Map Name", m_strName, IM_ARRAYSIZE(m_strName));

		ImGui::Separator();

		bool isInvalid = (strlen(m_strName) == 0);
		if (isInvalid)
		{
			ImGui::TextColored(ImVec4(1, 0, 0, 1), "Map name cannot be empty!");
		}

		// Disable load button if invalid
		ImGui::BeginDisabled(isInvalid);

		if (terrainMgr.GetMapPtr() == nullptr)
		{
			terrainMgr.GetTerrainManager()->CreateMap();
		}

		// load and Cancel buttons
		if (ImGui::Button("Load", ImVec2(120, 0)))
		{
			if (terrainMgr.LoadMap(m_strName))
			{
				showPopup = false;
				ImGui::CloseCurrentPopup();
			}
			else
			{
				syserr("Failed to Load Map {}", m_strName);
			}
		}
		ImGui::EndDisabled();

		if (ImGui::IsKeyPressed(ImGuiKey_Enter) && !isInvalid)
		{
			if (terrainMgr.LoadMap(m_strName))
			{
				showPopup = false;
				ImGui::CloseCurrentPopup();
			}
			else
			{
				syserr("Failed to Load Map {}", m_strName);
			}
		}

		ImGui::SameLine();
		if (ImGui::Button("Cancel", ImVec2(120, 0)))
		{
			showPopup = false;
			ImGui::CloseCurrentPopup();
		}

		ImGui::EndPopup();
	}
}

void CImGInterface::RenderTerrainHeightUI()
{
	static CTerrainManagerEditor& terrainMgr = CServiceLocator::Get<CTerrainManagerEditor>();

	if (terrainMgr.IsMapReady() == false)
	{
		ImGui::TextColored(ImVec4(1, 0, 0, 1), "You need to Load Map First.");
		return;
	}

	static bool bIsEditing = terrainMgr.IsEditingTerrain();
	static bool bIsEditingHeight = terrainMgr.IsEditingTerrainMode(ETerrainBrushMode::BRUSH_MODE_TERRAIN);

	ImVec2 buttonSize(125, 25);

	if (ImGui::Checkbox("Terrain Editing", &bIsEditing))
	{
		terrainMgr.SetEditingTerrain(bIsEditing);
	}

	ImGui::Separator();
	if (bIsEditing)
	{
		GLint iBrushRadius = terrainMgr.GetBrushSize();
		GLint iBrushStrength = terrainMgr.GetBrushStrength();

		if (ImGui::SliderInt("Brush Radius", &iBrushRadius, 0, 50))
		{
			terrainMgr.SetBrushSize(iBrushRadius);
		}
		if (ImGui::SliderInt("Brush Strength", &iBrushStrength, 0, 50))
		{
			terrainMgr.SetBrushStrength(iBrushStrength);
		}

		if (ImGui::Checkbox("Height Editing", &bIsEditingHeight))
		{
			terrainMgr.SetEditingTerrainMode(ETerrainBrushMode::BRUSH_MODE_TERRAIN);
		}

		if (bIsEditingHeight)
		{
			const char* items[] = { "No Brush", "Up Brush", "Down Brush", "Flatten Brush", "Smooth Brush", "Noise Brush" };
			static int current_item = 0; // Index of the selected item
			if (ImGui::BeginCombo("Terrain Brush", items[current_item])) // The second parameter is the label previewed before opening the combo.
			{
				for (int n = 0; n < arr_size(items); n++)
				{
					bool is_selected = (current_item == n);
					if (ImGui::Selectable(items[n], is_selected))
					{
						current_item = n;
						// Update terrain edit mode based on selection

						switch (current_item)
						{
						case 0: // Disable Edit Mode
							terrainMgr.SetBrushType(BRUSH_TYPE_NONE);
							break;

						case 1: // Up Brush
							terrainMgr.SetBrushType(BRUSH_TYPE_UP);
							break;

						case 2: // Down Brush
							terrainMgr.SetBrushType(BRUSH_TYPE_DOWN);
							break;

						case 3: // Flateen Brush
							terrainMgr.SetBrushType(BRUSH_TYPE_FLATTEN);
							break;

						case 4: // Smooth Brush
							terrainMgr.SetBrushType(BRUSH_TYPE_SMOOTH);
							break;

						case 5: // Noise Brush
							terrainMgr.SetBrushType(BRUSH_TYPE_NOISE);
							break;

						default:
							terrainMgr.SetBrushType(BRUSH_TYPE_NONE);
							break;
						}

						if (is_selected)
						{
							ImGui::SetItemDefaultFocus();   // set the initial focus when opening the combo (scrolling + for keyboard navigation support)
						}
					}
				}
				ImGui::EndCombo();
			}
		}
	}
}

void CImGInterface::RenderTerrainMaterialsUI()
{
	/*
	static CTerrainManagerEditor& terrainMgr = CServiceLocator::Get<CTerrainManagerEditor>();

	if (terrainMgr.IsMapReady() == false)
	{
		ImGui::TextColored(ImVec4(1, 0, 0, 1), "You need to Load Map First.");
		return;
	}

	static bool bIsEditing = terrainMgr.IsEditingTerrain();
	static bool bIsEditingMaterials = terrainMgr.IsEditingTerrainMode(ETerrainBrushMode::BRUSH_MODE_MATERIALS);;

	ImVec2 buttonSize(125, 25);

	if (ImGui::Checkbox("Terrain Editing", &bIsEditing))
	{
		terrainMgr.SetEditingTerrain(bIsEditing);
	}

	if (ImGui::Checkbox("Materials Editing", &bIsEditingMaterials))
	{
		terrainMgr.SetEditingTerrainMode(ETerrainBrushMode::BRUSH_MODE_MATERIALS);
	}


	CTerrainMaterials* pTerrainMaterials = terrainMgr.GetMapPtr()->GetTerrainMaterials();
	if (bIsEditingMaterials)
	{
		static int selectedMaterialIndex = -1;
		std::vector<const char*> materialNames;
		std::vector<int> materialIndices;

		for (int i = 0; i < pTerrainMaterials->GetMaterialsCount(); ++i)
		{
			const auto& mat = pTerrainMaterials->GetMaterial(i);
			if (!mat->name.empty())
			{
				materialNames.push_back(mat->name.c_str());
				materialIndices.push_back(i);
			}
		}

		ImGui::ListBox("##materials_list", &selectedMaterialIndex,
			materialNames.data(),
			static_cast<int>(materialNames.size()), 7);

		if (selectedMaterialIndex >= 0 && selectedMaterialIndex < (int)materialIndices.size())
		{
			int iActualIndex = materialIndices[selectedMaterialIndex];
			const auto& selectedMat = pTerrainMaterials->GetMaterial(iActualIndex);
			if (selectedMat->pAlbedo && selectedMat->pAlbedo->GetTextureID())
			{
				terrainMgr.SetCurrentEditingMaterialID(selectedMat->id);
				ImGui::Image((ImTextureID)(intptr_t)selectedMat->pAlbedo->GetTextureID(), ImVec2(128, 128), ImVec2(0, 0), ImVec2(1, 1), ImVec4(1, 1, 1, 1), ImVec4(1, 1, 1, 0.5));
			}
		}
	}

	static STerrainMaterial addedMaterial{};
	static STerrainMaterialCreateUI matUI{};
	if (ImGui::Button("Add Material"))
	{
		ImGui::OpenPopup("Add Terrain Material");
	}

	if (ImGui::BeginPopupModal("Add Terrain Material", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
	{
		ImGui::InputText("Name", matUI.name, IM_ARRAYSIZE(matUI.name));

		DrawTexturePickerRow("Albedo", matUI.albedoPath, matUI.pAlbedoPreview, "PickAlbedo");
		DrawTexturePickerRow("Normal", matUI.normalPath, matUI.pNormalPreview, "PickNormal");
		DrawTexturePickerRow("ORM", matUI.ormPath, matUI.pORMPreview, "PickORM");
		DrawTexturePickerRow("Height", matUI.heightPath, matUI.pHeightPreview, "PickHeight");

		bool ready = !matUI.albedoPath.empty() && !matUI.normalPath.empty() && !matUI.ormPath.empty() && !matUI.heightPath.empty() && matUI.name[0] != '\0';

		if (!ready)
		{
			ImGui::TextColored(ImVec4(1, 0.7f, 0.2f, 1), "Name, Albedo, Normal, ORM and Height are required.");
		}

		if (!ready)
		{
			ImGui::BeginDisabled();
		}

		if (ImGui::Button("Create Material"))
		{
			// Load textures, create STerrainMaterial, register in manager
			addedMaterial.name = matUI.name;
			addedMaterial.albedoPath = matUI.albedoPath;
			addedMaterial.normalPath = matUI.normalPath;
			addedMaterial.ormPath = matUI.ormPath;
			addedMaterial.heightPath = matUI.heightPath;

			pTerrainMaterials->AddMaterial(addedMaterial);

			ImGui::CloseCurrentPopup();
		}
		if (!ready) ImGui::EndDisabled();

		ImGui::SameLine();
		if (ImGui::Button("Cancel"))
		{
			ImGui::CloseCurrentPopup();
		}

		ImGui::EndPopup();
	}

	if (ImGui::Button("Save Materials"))
	{
		pTerrainMaterials->SaveMaterials();
	}*/

}

void CImGInterface::DrawTexturePickerRow(const char* label, std::string& path, ITexture2D*& preview, const char* dialogKey)
{
	/*
	ImGui::Text("%s", label);
	ImGui::SameLine(120.0f);

	ImGui::SetNextItemWidth(300.0f);
	ImGui::TextUnformatted(path.empty() ? "<none>" : path.c_str());

	ImGui::SameLine();
	if (ImGui::Button((std::string("Browse##") + dialogKey).c_str()))
	{
		IGFD::FileDialogConfig config;
		config.path = ".";
		ImGuiFileDialog::Instance()->OpenDialog(dialogKey, "Choose Texture", ".png,.jpg,.jpeg,.tga", config);
	}

	if (ImGuiFileDialog::Instance()->Display(dialogKey))
	{
		if (ImGuiFileDialog::Instance()->IsOk())
		{
			std::string filePathName = ImGuiFileDialog::Instance()->GetFilePathName();

			std::filesystem::path baseDir = "E:/AnubisEngine/";
			std::filesystem::path fullPath(filePathName);
			std::filesystem::path relativePath = std::filesystem::relative(fullPath, baseDir);

			path = relativePath.string();

			// preview = LoadTexturePreview(path);
		}

		ImGuiFileDialog::Instance()->Close();
	}

	if (preview && preview->GetTextureID())
	{
		ImGui::SameLine();
		ImGui::Image((ImTextureID)(intptr_t)preview->GetTextureID(), ImVec2(64, 64));
	}*/
}
