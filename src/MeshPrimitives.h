#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

struct SolidVertex {
    float px, py, pz;
    float nx, ny, nz;
    float r, g, b;
    float tint; // 1.0 = multiply by object tint color, 0.0 = fixed vertex color
};

struct SolidMeshData {
    std::vector<SolidVertex> vertices;
    std::vector<uint32_t> indices;
};

namespace MeshPrimitives {

inline void appendBox(SolidMeshData& mesh,
                      float cx, float cy, float cz,
                      float sx, float sy, float sz,
                      float r, float g, float b, float tint) {
    const float hx = 0.5f * sx;
    const float hy = 0.5f * sy;
    const float hz = 0.5f * sz;

    struct FaceDef {
        float nx, ny, nz;
        float v[4][3];
    };

    const FaceDef faces[6] = {
        // +X front
        { 1, 0, 0, {{ hx, -hy, -hz}, { hx,  hy, -hz}, { hx,  hy,  hz}, { hx, -hy,  hz}}},
        // -X rear
        {-1, 0, 0, {{-hx,  hy, -hz}, {-hx, -hy, -hz}, {-hx, -hy,  hz}, {-hx,  hy,  hz}}},
        // +Y left
        { 0, 1, 0, {{ hx,  hy, -hz}, {-hx,  hy, -hz}, {-hx,  hy,  hz}, { hx,  hy,  hz}}},
        // -Y right
        { 0,-1, 0, {{-hx, -hy, -hz}, { hx, -hy, -hz}, { hx, -hy,  hz}, {-hx, -hy,  hz}}},
        // +Z top
        { 0, 0, 1, {{-hx, -hy,  hz}, { hx, -hy,  hz}, { hx,  hy,  hz}, {-hx,  hy,  hz}}},
        // -Z bottom
        { 0, 0,-1, {{-hx,  hy, -hz}, { hx,  hy, -hz}, { hx, -hy, -hz}, {-hx, -hy, -hz}}},
    };

    for (const auto& f : faces) {
        uint32_t base = static_cast<uint32_t>(mesh.vertices.size());
        for (int i = 0; i < 4; ++i) {
            mesh.vertices.push_back({
                cx + f.v[i][0], cy + f.v[i][1], cz + f.v[i][2],
                f.nx, f.ny, f.nz,
                r, g, b, tint
            });
        }
        mesh.indices.push_back(base + 0);
        mesh.indices.push_back(base + 1);
        mesh.indices.push_back(base + 2);
        mesh.indices.push_back(base + 0);
        mesh.indices.push_back(base + 2);
        mesh.indices.push_back(base + 3);
    }
}

// Cylinder aligned along Y axis (ideal for wheels)
inline void appendWheelCylinder(SolidMeshData& mesh,
                                float radius, float width, int segments,
                                float tireR, float tireG, float tireB,
                                float rimR, float rimG, float rimB) {
    const float hy = 0.5f * width;
    const float rimRadius = radius * 0.62f;
    constexpr float pi = 3.14159265358979323846f;

    // Outer tread band
    uint32_t treadBase = static_cast<uint32_t>(mesh.vertices.size());
    for (int i = 0; i <= segments; ++i) {
        float a = 2.0f * pi * static_cast<float>(i) / segments;
        float ca = std::cos(a);
        float sa = std::sin(a);
        float x = radius * ca;
        float z = radius * sa;
        mesh.vertices.push_back({x, -hy, z, ca, 0.0f, sa, tireR, tireG, tireB, 0.0f});
        mesh.vertices.push_back({x,  hy, z, ca, 0.0f, sa, tireR, tireG, tireB, 0.0f});
    }
    for (int i = 0; i < segments; ++i) {
        uint32_t i0 = treadBase + static_cast<uint32_t>(i * 2);
        mesh.indices.push_back(i0);
        mesh.indices.push_back(i0 + 2);
        mesh.indices.push_back(i0 + 3);
        mesh.indices.push_back(i0);
        mesh.indices.push_back(i0 + 3);
        mesh.indices.push_back(i0 + 1);
    }

    // Sidewalls & rims (both +Y and -Y sides)
    for (int side = -1; side <= 1; side += 2) {
        float y = side * hy;
        float ny = static_cast<float>(side);

        // Tire sidewall ring (rimRadius -> radius)
        uint32_t ringBase = static_cast<uint32_t>(mesh.vertices.size());
        for (int i = 0; i <= segments; ++i) {
            float a = 2.0f * pi * static_cast<float>(i) / segments;
            float ca = std::cos(a);
            float sa = std::sin(a);
            mesh.vertices.push_back({rimRadius * ca, y, rimRadius * sa, 0.0f, ny, 0.0f, tireR, tireG, tireB, 0.0f});
            mesh.vertices.push_back({radius * ca,    y, radius * sa,    0.0f, ny, 0.0f, tireR, tireG, tireB, 0.0f});
        }
        for (int i = 0; i < segments; ++i) {
            uint32_t i0 = ringBase + static_cast<uint32_t>(i * 2);
            if (side > 0) {
                mesh.indices.push_back(i0);
                mesh.indices.push_back(i0 + 1);
                mesh.indices.push_back(i0 + 3);
                mesh.indices.push_back(i0);
                mesh.indices.push_back(i0 + 3);
                mesh.indices.push_back(i0 + 2);
            } else {
                mesh.indices.push_back(i0);
                mesh.indices.push_back(i0 + 3);
                mesh.indices.push_back(i0 + 1);
                mesh.indices.push_back(i0);
                mesh.indices.push_back(i0 + 2);
                mesh.indices.push_back(i0 + 3);
            }
        }

        // Inner rim disc with spoke contrast
        uint32_t centerIdx = static_cast<uint32_t>(mesh.vertices.size());
        mesh.vertices.push_back({0.0f, y, 0.0f, 0.0f, ny, 0.0f, rimR * 0.6f, rimG * 0.6f, rimB * 0.6f, 0.0f});
        uint32_t rimVertBase = static_cast<uint32_t>(mesh.vertices.size());
        for (int i = 0; i <= segments; ++i) {
            float a = 2.0f * pi * static_cast<float>(i) / segments;
            float ca = std::cos(a);
            float sa = std::sin(a);
            bool spoke = ((i % 4) == 0);
            float mul = spoke ? 1.0f : 0.45f;
            mesh.vertices.push_back({
                rimRadius * ca, y, rimRadius * sa,
                0.0f, ny, 0.0f,
                rimR * mul, rimG * mul, rimB * mul, 0.0f
            });
        }
        for (int i = 0; i < segments; ++i) {
            if (side > 0) {
                mesh.indices.push_back(centerIdx);
                mesh.indices.push_back(rimVertBase + static_cast<uint32_t>(i) + 1);
                mesh.indices.push_back(rimVertBase + static_cast<uint32_t>(i));
            } else {
                mesh.indices.push_back(centerIdx);
                mesh.indices.push_back(rimVertBase + static_cast<uint32_t>(i));
                mesh.indices.push_back(rimVertBase + static_cast<uint32_t>(i) + 1);
            }
        }
    }
}

// Cylinder aligned along Z axis (for bike forks, suspension struts, exhausts)
inline void appendCylinderZ(SolidMeshData& mesh,
                            float cx, float cy, float cz,
                            float radius, float height, int segments,
                            float r, float g, float b, float tint) {
    constexpr float pi = 3.14159265358979323846f;
    float hz = 0.5f * height;
    uint32_t base = static_cast<uint32_t>(mesh.vertices.size());

    for (int i = 0; i <= segments; ++i) {
        float a = 2.0f * pi * static_cast<float>(i) / segments;
        float ca = std::cos(a);
        float sa = std::sin(a);
        mesh.vertices.push_back({cx + radius * ca, cy + radius * sa, cz - hz, ca, sa, 0.0f, r, g, b, tint});
        mesh.vertices.push_back({cx + radius * ca, cy + radius * sa, cz + hz, ca, sa, 0.0f, r, g, b, tint});
    }
    for (int i = 0; i < segments; ++i) {
        uint32_t i0 = base + static_cast<uint32_t>(i * 2);
        mesh.indices.push_back(i0);
        mesh.indices.push_back(i0 + 2);
        mesh.indices.push_back(i0 + 3);
        mesh.indices.push_back(i0);
        mesh.indices.push_back(i0 + 3);
        mesh.indices.push_back(i0 + 1);
    }
}

inline void appendCheckeredSphere(SolidMeshData& mesh,
                                  float radius, int stacks, int slices,
                                  bool checkered) {
    constexpr float pi = 3.14159265358979323846f;
    for (int i = 0; i < stacks; ++i) {
        float phi0 = pi * (static_cast<float>(i) / stacks - 0.5f);
        float phi1 = pi * (static_cast<float>(i + 1) / stacks - 0.5f);
        for (int j = 0; j < slices; ++j) {
            float th0 = 2.0f * pi * static_cast<float>(j) / slices;
            float th1 = 2.0f * pi * static_cast<float>(j + 1) / slices;

            bool primary = !checkered || (((i / 2 + j / 2) % 2) == 0);
            float r = primary ? 1.0f : 0.92f;
            float g = primary ? 1.0f : 0.92f;
            float b = primary ? 1.0f : 0.94f;
            float tint = primary ? 1.0f : 0.0f;

            auto makeV = [&](float phi, float th) -> SolidVertex {
                float cp = std::cos(phi), sp = std::sin(phi);
                float ct = std::cos(th), st = std::sin(th);
                float nx = cp * ct, ny = cp * st, nz = sp;
                return {radius * nx, radius * ny, radius * nz, nx, ny, nz, r, g, b, tint};
            };

            uint32_t base = static_cast<uint32_t>(mesh.vertices.size());
            mesh.vertices.push_back(makeV(phi0, th0));
            mesh.vertices.push_back(makeV(phi0, th1));
            mesh.vertices.push_back(makeV(phi1, th1));
            mesh.vertices.push_back(makeV(phi1, th0));

            mesh.indices.push_back(base + 0);
            mesh.indices.push_back(base + 1);
            mesh.indices.push_back(base + 2);
            mesh.indices.push_back(base + 0);
            mesh.indices.push_back(base + 2);
            mesh.indices.push_back(base + 3);
        }
    }
}

inline SolidMeshData buildSmallCarChassis() {
    SolidMeshData m;
    // Chassis reference z=0 is restHeight (0.28m above ground); wheel centers are near z=-0.04
    // Main lower body (length 2.40m, width 1.12m, height 0.34m)
    appendBox(m, 0.0f, 0.0f, 0.14f, 2.38f, 1.12f, 0.34f, 1.0f, 1.0f, 1.0f, 1.0f);
    // Upper cabin / greenhouse
    appendBox(m, -0.14f, 0.0f, 0.46f, 1.18f, 0.92f, 0.34f, 0.14f, 0.19f, 0.25f, 0.0f);
    // Roof panel (body color)
    appendBox(m, -0.15f, 0.0f, 0.64f, 1.02f, 0.88f, 0.05f, 1.0f, 1.0f, 1.0f, 1.0f);
    // Hood bulge
    appendBox(m, 0.72f, 0.0f, 0.32f, 0.76f, 0.94f, 0.06f, 0.95f, 0.95f, 0.95f, 1.0f);
    // Front & rear bumpers
    appendBox(m,  1.21f, 0.0f, 0.05f, 0.08f, 1.10f, 0.14f, 0.16f, 0.17f, 0.19f, 0.0f);
    appendBox(m, -1.21f, 0.0f, 0.05f, 0.08f, 1.10f, 0.14f, 0.16f, 0.17f, 0.19f, 0.0f);
    // Side skirts
    appendBox(m, 0.0f,  0.57f, 0.02f, 1.30f, 0.04f, 0.08f, 0.18f, 0.19f, 0.21f, 0.0f);
    appendBox(m, 0.0f, -0.57f, 0.02f, 1.30f, 0.04f, 0.08f, 0.18f, 0.19f, 0.21f, 0.0f);
    // Side mirrors
    appendBox(m, 0.32f,  0.56f, 0.36f, 0.10f, 0.12f, 0.07f, 1.0f, 1.0f, 1.0f, 1.0f);
    appendBox(m, 0.32f, -0.56f, 0.36f, 0.10f, 0.12f, 0.07f, 1.0f, 1.0f, 1.0f, 1.0f);
    // Headlights (warm white/yellow)
    appendBox(m,  1.19f,  0.38f, 0.20f, 0.05f, 0.20f, 0.09f, 1.0f, 0.95f, 0.70f, 0.0f);
    appendBox(m,  1.19f, -0.38f, 0.20f, 0.05f, 0.20f, 0.09f, 1.0f, 0.95f, 0.70f, 0.0f);
    // Taillights (red)
    appendBox(m, -1.19f,  0.38f, 0.20f, 0.05f, 0.22f, 0.09f, 1.0f, 0.15f, 0.12f, 0.0f);
    appendBox(m, -1.19f, -0.38f, 0.20f, 0.05f, 0.22f, 0.09f, 1.0f, 0.15f, 0.12f, 0.0f);
    // Rear spoiler
    appendBox(m, -1.08f, 0.0f, 0.37f, 0.16f, 1.02f, 0.04f, 0.18f, 0.18f, 0.20f, 0.0f);
    return m;
}

inline SolidMeshData buildCarWheel() {
    SolidMeshData m;
    appendWheelCylinder(m, 0.24f, 0.16f, 24, 0.13f, 0.13f, 0.14f, 0.78f, 0.80f, 0.84f);
    return m;
}

inline SolidMeshData buildBikeFrame() {
    SolidMeshData m;
    // Reference z=0 is restHeight (0.34m above ground)
    // Engine / lower frame block
    appendBox(m, -0.05f, 0.0f, 0.02f, 0.65f, 0.24f, 0.28f, 0.25f, 0.27f, 0.30f, 0.0f);
    // Rear swingarm
    appendBox(m, -0.44f,  0.07f, -0.04f, 0.52f, 0.04f, 0.06f, 0.55f, 0.58f, 0.62f, 0.0f);
    appendBox(m, -0.44f, -0.07f, -0.04f, 0.52f, 0.04f, 0.06f, 0.55f, 0.58f, 0.62f, 0.0f);
    // Exhaust muffler
    appendBox(m, -0.48f, -0.14f, -0.02f, 0.48f, 0.06f, 0.07f, 0.72f, 0.75f, 0.78f, 0.0f);
    // Fuel tank (painted)
    appendBox(m,  0.14f, 0.0f, 0.27f, 0.44f, 0.28f, 0.20f, 1.0f, 1.0f, 1.0f, 1.0f);
    // Tail fairing (painted)
    appendBox(m, -0.52f, 0.0f, 0.25f, 0.44f, 0.22f, 0.12f, 1.0f, 1.0f, 1.0f, 1.0f);
    // Seat
    appendBox(m, -0.22f, 0.0f, 0.24f, 0.40f, 0.24f, 0.08f, 0.14f, 0.14f, 0.16f, 0.0f);
    // Taillight
    appendBox(m, -0.75f, 0.0f, 0.25f, 0.05f, 0.12f, 0.06f, 1.0f, 0.14f, 0.10f, 0.0f);
    // Compact rider torso + helmet for scale & lean readability
    appendBox(m, -0.16f, 0.0f, 0.50f, 0.26f, 0.30f, 0.42f, 0.18f, 0.20f, 0.24f, 0.0f);
    // Rider helmet
    appendBox(m, -0.04f, 0.0f, 0.82f, 0.24f, 0.22f, 0.22f, 0.94f, 0.94f, 0.96f, 0.0f);
    // Helmet visor
    appendBox(m,  0.07f, 0.0f, 0.81f, 0.06f, 0.18f, 0.09f, 0.10f, 0.14f, 0.22f, 0.0f);
    return m;
}

inline SolidMeshData buildBikeFork() {
    SolidMeshData m;
    // Positioned at steering head (x=+0.45, z=+0.34), extending down to front wheel (x=+0.675, z=-0.06)
    // Fork tubes
    appendCylinderZ(m, 0.08f,  0.08f, -0.14f, 0.025f, 0.56f, 12, 0.78f, 0.80f, 0.85f, 0.0f);
    appendCylinderZ(m, 0.08f, -0.08f, -0.14f, 0.025f, 0.56f, 12, 0.78f, 0.80f, 0.85f, 0.0f);
    // Front fairing / cowl (painted)
    appendBox(m, 0.14f, 0.0f, 0.04f, 0.24f, 0.24f, 0.22f, 1.0f, 1.0f, 1.0f, 1.0f);
    // Headlight
    appendBox(m, 0.26f, 0.0f, 0.02f, 0.05f, 0.14f, 0.09f, 1.0f, 0.96f, 0.75f, 0.0f);
    // Handlebars
    appendBox(m, 0.02f, 0.0f, 0.18f, 0.05f, 0.64f, 0.04f, 0.20f, 0.22f, 0.24f, 0.0f);
    return m;
}

inline SolidMeshData buildBikeWheel() {
    SolidMeshData m;
    appendWheelCylinder(m, 0.28f, 0.11f, 24, 0.13f, 0.13f, 0.14f, 0.80f, 0.82f, 0.86f);
    return m;
}

inline SolidMeshData buildProbeBall() {
    SolidMeshData m;
    appendCheckeredSphere(m, 0.30f, 16, 24, true);
    return m;
}

inline SolidMeshData buildContactMarkerSphere() {
    SolidMeshData m;
    appendCheckeredSphere(m, 0.05f, 10, 14, false);
    return m;
}

} // namespace MeshPrimitives
