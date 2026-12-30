#include "TerrainRenderer/TerrainRenderer.h"

bool CTerrainRenderer::Initialize(int32_t terrainsX, int32_t terrainsZ, uint32_t vertices, uint32_t indices)
{
	return (true);
}

bool CTerrainRenderer::InitializeTerrainBuffers(int32_t terrainsX, int32_t terrainsZ, uint32_t vertices, uint32_t indices)
{
	return (true);
}

void CTerrainRenderer::Destroy()
{

}

void CTerrainRenderer::DestroyTerrainBuffers()
{

}

void CTerrainRenderer::SetIsInitialized(bool bIsInitialized)
{
	m_bIsInitialized = bIsInitialized;
}

bool CTerrainRenderer::IsInitialized() const
{
	return (m_bIsInitialized);
}