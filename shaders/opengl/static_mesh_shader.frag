#version 460

layout (location = 0) in vec2 fragTexCoord;
layout (location = 0) out vec4 outColor;

layout(binding = 0) uniform sampler2D uDiffuseMap;
layout(binding = 1) uniform sampler2D uSpecularMap;
layout(binding = 2) uniform sampler2D uAlbedoMap;
layout(binding = 3) uniform sampler2D uRoughnessMap;
layout(binding = 4) uniform sampler2D uMetallicMap;
layout(binding = 5) uniform sampler2D uNormalMap;

void main()
{
    vec4 texColor = texture(uDiffuseMap, fragTexCoord);
    vec3 color = texColor.rgb;
    // (Future lighting / PBR calculations happen here in linear space)

    // Linear -> sRGB (for UNORM swapchains)
    color = pow(max(color, vec3(0.0)), vec3(1.0 / 2.2));
    outColor = vec4(color, texColor.a);
}
