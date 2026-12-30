#pragma once

#include "API/RenderObject.h"

class IComponent
{
public:
    virtual ~IComponent() = default;
    virtual void Update(float deltaTime) {};
    virtual void CollectRenderItems(std::vector<SRenderInstance>& outItems) {};
};
