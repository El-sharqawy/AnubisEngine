#pragma once

#define IMGUI_DEFINE_MATH_OPERATORS

#include "imgui.h"

#define arr_size(arr) (sizeof(arr) / sizeof(arr[0]))

class ITexture2D;

struct STerrainMaterialCreateUI
{
	char name[128] = "";
	std::string albedoPath;
	std::string normalPath;
	std::string ormPath;
	std::string heightPath;

	ITexture2D* pAlbedoPreview = nullptr;
	ITexture2D* pNormalPreview = nullptr;
	ITexture2D* pORMPreview = nullptr;
	ITexture2D* pHeightPreview = nullptr;
};

class CImGInterface
{
public:
	/**
	 * @brief Default constructor for CUserInterface.
	 *
	 * Initializes member variables to default states.
	 */
	CImGInterface() = default;

	/**
	 * @brief Destructor that cleans up ImGui resources.
	 */
	~CImGInterface() = default;

	/**
	 * @brief Initializes Variables and ImGui context and configures settings.
	 *
	 * Sets up ImGui with default configurations, styles, and
	 * platform/renderer bindings for OpenGL and GLFW.
	 */
	void Initialize(EGraphicsAPI graphicsAPI);

	/**
	 * @brief Initializes the ImGui context and configures settings.
	 *
	 * This function sets up the ImGui library by creating a new context,
	 * configuring input options, applying a dark style, and initializing
	 * platform and renderer bindings for OpenGL and GLFW.
	 */
	void InitializeImGui();

	/**
	 * @brief Cleans up ImGui resources.
	 *
	 * Shuts down ImGui and releases all allocated resources.
	 */
	void Destroy();

	/**
	 * @brief Starts a new ImGui frame.
	 *
	 * Prepares ImGui for rendering a new frame by setting up
	 * necessary state and calling ImGui's NewFrame functions and
	 * Finalizes the ImGui frame and issues draw calls to render
	 * the GUI elements to the screen.
	 */
	void Render();

	/**
	 * @brief Renders the main menu bar.
	 *
	 * Creates and displays the main menu bar with options
	 * such as File, Edit, and View.
	 */
	void RenderMainMenuBar();

	/**
	 * @brief Renders the main engine UI panels.
	 *
	 * Displays various engine-related UI components,
	 * including data, shaders, and textures panels.
	 */
	void RenderEngineMainUI();

	/**
	 * @brief Renders the engine data UI panel.
	 *
	 * Displays information about the engine version,
	 * build date, and build time.
	 */
	void RenderEngineDataUI();

	void RenderCreateNewMapPopUP(bool& showPopup);
	void RenderLoadMapPopUP(bool& showPopup);

	void RenderTerrainHeightUI();
	void RenderTerrainMaterialsUI();

	/**
	 * @brief Renders the engine shaders UI panel.
	 *
	 * Displays a list of loaded shaders and their details.
	 */
	void RenderEngineShadersUI();

	/**
	 * @brief Renders the engine textures UI panel.
	 *
	 * Displays a list of loaded textures and their details.
	 */
	void RenderEnigneTexturesUI();

	bool IsDemoWindowShown() const { return m_bShowDemoWindow; }
	void SetShowDemoWindow(bool bShow) { m_bShowDemoWindow = bShow; }

	bool AreShadersDirty() const { return m_bShadersDirty; }
	void SetShadersDirty(bool bDirty) { m_bShadersDirty = bDirty; }
	bool AreTexturesDirty() const { return m_bTexturesDirty; }
	void SetTexturesDirty(bool bDirty) { m_bTexturesDirty = bDirty; }
	void DrawTexturePickerRow(const char* label, std::string& path, ITexture2D*& preview, const char* dialogKey);

private:
	EGraphicsAPI m_eGraphicsAPI;

	VkDevice m_vkDevice = VK_NULL_HANDLE;
	VkDescriptorPool m_vkDescriptorPool = VK_NULL_HANDLE;

	bool m_bShowDemoWindow = false;

	std::vector<const char*> m_mCachedShaderNames;
	bool m_bShadersDirty; // Start true to build the list the first time

	std::vector<const char*> m_mCachedTextureNames;
	bool m_bTexturesDirty; // Start true to build the list the first time
};