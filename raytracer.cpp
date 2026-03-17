#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <vector>
#include <limits>
#include <random>
#include <chrono>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

struct Vec3 {
    float x, y, z;
    Vec3() : x(0), y(0), z(0) {}
    Vec3(float x, float y, float z) : x(x), y(y), z(z) {}
    Vec3 operator+(const Vec3& v) const { return Vec3(x + v.x, y + v.y, z + v.z); }
    Vec3 operator-(const Vec3& v) const { return Vec3(x - v.x, y - v.y, z - v.z); }
    Vec3 operator*(float t) const { return Vec3(x * t, y * t, z * t); }
    Vec3 operator*(const Vec3& v) const { return Vec3(x * v.x, y * v.y, z * v.z); }
    Vec3 operator/(float t) const { return Vec3(x / t, y / t, z / t); }
    Vec3 operator-() const { return Vec3(-x, -y, -z); }
    Vec3& operator+=(const Vec3& v) { x += v.x; y += v.y; z += v.z; return *this; }
    Vec3& operator-=(const Vec3& v) { x -= v.x; y -= v.y; z -= v.z; return *this; }
    Vec3& operator*=(float t) { x *= t; y *= t; z *= t; return *this; }
    float dot(const Vec3& v) const { return x * v.x + y * v.y + z * v.z; }
    Vec3 cross(const Vec3& v) const {
        return Vec3(y * v.z - z * v.y, z * v.x - x * v.z, x * v.y - y * v.x);
    }
    float length() const { return std::sqrt(x * x + y * y + z * z); }
    Vec3 normalized() const { float len = length(); return len > 0 ? *this / len : Vec3(); }
};

inline Vec3 operator*(float t, const Vec3& v) { return v * t; }
static float clampf(float v, float lo, float hi) { return std::max(lo, std::min(hi, v)); }
static Vec3 reflect(const Vec3& I, const Vec3& N) { return I - N * (2.0f * I.dot(N)); }

// Snell's law refraction. I and N must be normalized. etaRatio = etaI/etaT.
// N must point against the incoming ray (i.e. dot(I,N) < 0).
static bool refract(const Vec3& I, const Vec3& N, float etaRatio, Vec3& refracted) {
    float cosI = -I.dot(N); // positive because N faces against I
    float sin2T = etaRatio * etaRatio * (1.0f - cosI * cosI);
    if (sin2T >= 1.0f) return false; // total internal reflection
    float cosT = std::sqrt(1.0f - sin2T);
    refracted = I * etaRatio + N * (etaRatio * cosI - cosT);
    return true;
}

// Schlick approximation. cosI = |dot(I, N)|, etaI/etaT passed explicitly.
static float fresnelSchlick(float cosI, float etaI, float etaT) {
    float r0 = (etaI - etaT) / (etaI + etaT);
    r0 = r0 * r0;
    return r0 + (1.0f - r0) * std::pow(1.0f - cosI, 5.0f);
}

struct Ray {
    Vec3 origin, direction;
    Ray() {}
    Ray(const Vec3& o, const Vec3& d) : origin(o), direction(d) {}
    Vec3 at(float t) const { return origin + direction * t; }
};

struct Material {
    Vec3 color;
    float ambient, diffuse, specular, shininess;
    float reflectivity, transparency, ior;
    Material()
        : color(1,1,1), ambient(0.1f), diffuse(0.7f), specular(0.5f), shininess(32.0f),
          reflectivity(0.0f), transparency(0.0f), ior(1.0f) {}
    Material(const Vec3& c, float a, float d, float s, float sh,
             float refl = 0.0f, float transp = 0.0f, float ior_ = 1.0f)
        : color(c), ambient(a), diffuse(d), specular(s), shininess(sh),
          reflectivity(refl), transparency(transp), ior(ior_) {}
};

struct HitInfo {
    bool hit;
    float t;
    Vec3 point, normal;
    bool frontFace; // true if ray hits the outside of the surface
    Material material;
    HitInfo() : hit(false), t(std::numeric_limits<float>::max()), frontFace(true) {}

    // outwardNormal must point away from the surface center (outward).
    // This sets normal so it always opposes the ray direction.
    void setFaceNormal(const Ray& ray, const Vec3& outwardNormal) {
        frontFace = ray.direction.dot(outwardNormal) < 0.0f;
        normal = frontFace ? outwardNormal : -outwardNormal;
    }
};

struct AABB {
    Vec3 mn, mx;
    AABB() : mn(Vec3( 1e30f,  1e30f,  1e30f)),
             mx(Vec3(-1e30f, -1e30f, -1e30f)) {}
    AABB(const Vec3& a, const Vec3& b) : mn(a), mx(b) {}

    bool hit(const Ray& ray, float tMin, float tMax) const {
        const float* o = &ray.origin.x;
        const float* d = &ray.direction.x;
        const float* lo = &mn.x;
        const float* hi = &mx.x;
        for (int i = 0; i < 3; i++) {
            float invD = 1.0f / d[i];
            float t0 = (lo[i] - o[i]) * invD;
            float t1 = (hi[i] - o[i]) * invD;
            if (invD < 0.0f) std::swap(t0, t1);
            tMin = t0 > tMin ? t0 : tMin;
            tMax = t1 < tMax ? t1 : tMax;
            if (tMax <= tMin) return false;
        }
        return true;
    }

    static AABB surrounding(const AABB& a, const AABB& b) {
        return AABB(
            Vec3(std::min(a.mn.x, b.mn.x), std::min(a.mn.y, b.mn.y), std::min(a.mn.z, b.mn.z)),
            Vec3(std::max(a.mx.x, b.mx.x), std::max(a.mx.y, b.mx.y), std::max(a.mx.z, b.mx.z))
        );
    }

    // Longest axis: 0=x, 1=y, 2=z
    int longestAxis() const {
        Vec3 e = mx - mn;
        if (e.x >= e.y && e.x >= e.z) return 0;
        if (e.y >= e.z) return 1;
        return 2;
    }
};

struct Sphere {
    Vec3 center;
    float radius;
    Material material;
    Sphere() {}
    Sphere(const Vec3& c, float r, const Material& m) : center(c), radius(r), material(m) {}

    AABB boundingBox() const {
        Vec3 rv(radius, radius, radius);
        return AABB(center - rv, center + rv);
    }

    bool intersect(const Ray& ray, float tMin, float tMax, HitInfo& info) const {
        Vec3 oc = ray.origin - center;
        float a = ray.direction.dot(ray.direction);
        float b = 2.0f * oc.dot(ray.direction);
        float c = oc.dot(oc) - radius * radius;
        float disc = b * b - 4.0f * a * c;
        if (disc < 0.0f) return false;
        float sqrtD = std::sqrt(disc);
        float t = (-b - sqrtD) / (2.0f * a);
        if (t < tMin || t > tMax) {
            t = (-b + sqrtD) / (2.0f * a);
            if (t < tMin || t > tMax) return false;
        }
        info.hit = true;
        info.t = t;
        info.point = ray.at(t);
        Vec3 outward = (info.point - center) / radius;
        info.setFaceNormal(ray, outward);
        info.material = material;
        return true;
    }
};

struct Plane {
    Vec3 point, normal;
    Material material;
    Plane() {}
    Plane(const Vec3& p, const Vec3& n, const Material& m)
        : point(p), normal(n.normalized()), material(m) {}

    bool intersect(const Ray& ray, float tMin, float tMax, HitInfo& info) const {
        float denom = normal.dot(ray.direction);
        if (std::abs(denom) < 1e-6f) return false;
        float t = (point - ray.origin).dot(normal) / denom;
        if (t < tMin || t > tMax) return false;
        info.hit = true;
        info.t = t;
        info.point = ray.at(t);
        info.setFaceNormal(ray, normal);
        info.material = material;
        // Checkerboard — floor() handles negatives correctly, bitwise & avoids signed modulo
        int xc = (int)std::floor(info.point.x / 2.0f);
        int zc = (int)std::floor(info.point.z / 2.0f);
        if (((xc + zc) & 1) == 0) info.material.color = info.material.color * 0.5f;
        return true;
    }
};

// BVH node. Leaves have sphereIndex >= 0. Internal nodes have left/right >= 0.
struct BVHNode {
    AABB box;
    int left, right;   // child node indices (-1 if leaf)
    int sphereIndex;   // sphere index (-1 if internal)
};

static int buildBVH(std::vector<BVHNode>& nodes, std::vector<Sphere>& spheres,
                    std::vector<int>& indices, int start, int end) {
    // Compute bounds for this range
    AABB box;
    for (int i = start; i < end; i++)
        box = AABB::surrounding(box, spheres[indices[i]].boundingBox());

    int nodeIdx = (int)nodes.size();
    nodes.push_back(BVHNode());
    BVHNode& node = nodes.back(); // safe: we reserved enough
    node.box = box;

    int span = end - start;
    if (span == 1) {
        node.left = node.right = -1;
        node.sphereIndex = indices[start];
        return nodeIdx;
    }

    // Split on longest axis at median
    int axis = box.longestAxis();
    std::sort(indices.begin() + start, indices.begin() + end, [&](int a, int b) {
        float ca = axis == 0 ? spheres[a].center.x : (axis == 1 ? spheres[a].center.y : spheres[a].center.z);
        float cb = axis == 0 ? spheres[b].center.x : (axis == 1 ? spheres[b].center.y : spheres[b].center.z);
        return ca < cb;
    });

    int mid = start + span / 2;
    nodes[nodeIdx].sphereIndex = -1;
    // Reserve enough capacity before recursing to avoid reallocation
    nodes.reserve(nodes.size() + 2 * (size_t)(end - start));
    // Use nodes[nodeIdx] directly — never hold a reference across recursive calls
    // because push_back inside the recursion changes nodes.back()
    nodes[nodeIdx].left  = buildBVH(nodes, spheres, indices, start, mid);
    nodes[nodeIdx].right = buildBVH(nodes, spheres, indices, mid, end);
    return nodeIdx;
}

// Fixed-size traversal stack — avoids heap allocation per ray
static const int BVH_STACK_SIZE = 64;

static bool hitBVH(const std::vector<BVHNode>& nodes, const std::vector<Sphere>& spheres,
                   int root, const Ray& ray, float tMin, float tMax, HitInfo& hit) {
    if (root < 0) return false;
    int stack[BVH_STACK_SIZE];
    int top = 0;
    stack[top++] = root;
    bool hitAnything = false;

    while (top > 0) {
        const BVHNode& node = nodes[stack[--top]];
        if (!node.box.hit(ray, tMin, tMax)) continue;

        if (node.sphereIndex >= 0) {
            // Leaf
            HitInfo tmp;
            if (spheres[node.sphereIndex].intersect(ray, tMin, tMax, tmp)) {
                hitAnything = true;
                tMax = tmp.t; // tighten for early exit
                hit = tmp;
            }
        } else {
            // Push both children; check near child last (it's popped first)
            if (top + 2 <= BVH_STACK_SIZE) {
                stack[top++] = node.left;
                stack[top++] = node.right;
            }
        }
    }
    return hitAnything;
}

struct Scene {
    std::vector<Sphere> spheres;
    std::vector<Plane> planes;
    std::vector<BVHNode> bvhNodes;
    int bvhRoot;
    Vec3 lightPos, lightColor, ambientColor, backgroundColor;
    int maxDepth;

    Scene() : bvhRoot(-1), lightPos(0,5,2), lightColor(1,1,1),
              ambientColor(0.1f,0.1f,0.1f), backgroundColor(0.6f,0.8f,1.0f), maxDepth(5) {}

    void addSphere(const Sphere& s) { spheres.push_back(s); }
    void addPlane(const Plane& p) { planes.push_back(p); }

    void build() {
        bvhNodes.clear();
        if (spheres.empty()) return;
        bvhNodes.reserve(2 * spheres.size());
        std::vector<int> indices(spheres.size());
        for (int i = 0; i < (int)spheres.size(); i++) indices[i] = i;
        bvhRoot = buildBVH(bvhNodes, spheres, indices, 0, (int)spheres.size());
    }

    HitInfo intersect(const Ray& ray, float tMin = 0.001f,
                      float tMax = std::numeric_limits<float>::max()) const {
        HitInfo closest;
        hitBVH(bvhNodes, spheres, bvhRoot, ray, tMin, tMax, closest);
        if (closest.hit) tMax = closest.t;
        for (const auto& plane : planes) {
            HitInfo info;
            if (plane.intersect(ray, tMin, tMax, info)) { closest = info; tMax = info.t; }
        }
        return closest;
    }

    bool inShadow(const Vec3& point) const {
        Vec3 toLight = lightPos - point;
        float dist = toLight.length();
        Ray shadowRay(point, toLight / dist);
        HitInfo sh = intersect(shadowRay, 1e-3f, dist - 1e-3f);
        return sh.hit;
    }

    Vec3 shadePhong(const HitInfo& hit, const Ray& ray) const {
        Vec3 color = hit.material.color * hit.material.ambient * ambientColor;
        if (inShadow(hit.point)) return color;
        Vec3 L = (lightPos - hit.point).normalized();
        Vec3 N = hit.normal;
        float diff = std::max(0.0f, N.dot(L));
        color += hit.material.color * hit.material.diffuse * diff * lightColor;
        Vec3 V = (-ray.direction).normalized();
        Vec3 R = reflect(-L, N).normalized();
        float spec = std::pow(std::max(0.0f, V.dot(R)), hit.material.shininess);
        color += lightColor * hit.material.specular * spec;
        return color;
    }

    Vec3 trace(const Ray& ray, int depth) const {
        if (depth <= 0) return backgroundColor;

        HitInfo hit = intersect(ray);
        if (!hit.hit) {
            float t = 0.5f * (ray.direction.y + 1.0f);
            return backgroundColor * t + Vec3(1,1,1) * (1.0f - t);
        }

        Vec3 result = shadePhong(hit, ray);
        const Material& mat = hit.material;
        bool hasRefl  = mat.reflectivity > 0.0f;
        bool hasRefr  = mat.transparency > 0.0f;

        if (!hasRefl && !hasRefr) return result;

        // etaI and etaT depend on whether we are entering or exiting
        float etaI = hit.frontFace ? 1.0f : mat.ior;
        float etaT = hit.frontFace ? mat.ior : 1.0f;
        float cosI  = std::abs(ray.direction.normalized().dot(hit.normal));
        float kr    = hasRefr ? fresnelSchlick(cosI, etaI, etaT) : mat.reflectivity;

        // Reflection: offset along the normal that faces away from the surface
        Vec3 reflDir = reflect(ray.direction, hit.normal).normalized();
        Ray  reflRay(hit.point + hit.normal * 1e-3f, reflDir);
        result += trace(reflRay, depth - 1) * kr;

        if (hasRefr && kr < 1.0f) {
            // etaRatio = etaI / etaT
            float etaRatio = etaI / etaT;
            // hit.normal already faces against the ray, so we can pass it directly
            Vec3 refrDir;
            if (refract(ray.direction.normalized(), hit.normal, etaRatio, refrDir)) {
                // Offset along -normal (into the surface) so we start inside
                Ray refrRay(hit.point - hit.normal * 1e-3f, refrDir.normalized());
                result += trace(refrRay, depth - 1) * (1.0f - kr) * mat.transparency;
            }
        }

        return result;
    }
};

int main() {
    const int WIDTH  = 800;
    const int HEIGHT = 800;
    const int SAMPLES = 8;

    Vec3 cameraPos(0, 3, 6), cameraTarget(0, 0, 0), up(0, 1, 0);
    Vec3 forward = (cameraTarget - cameraPos).normalized();
    Vec3 right   = forward.cross(up).normalized();
    Vec3 camUp   = right.cross(forward).normalized();
    float fov        = 60.0f * (float)M_PI / 180.0f;
    float halfHeight = std::tan(fov / 2.0f);
    float halfWidth  = halfHeight * (float)WIDTH / (float)HEIGHT;

    std::mt19937 rng(42);
    std::uniform_real_distribution<float> dist(0.0f, 1.0f);

    Scene scene;
    scene.lightPos  = Vec3(5, 8, 5);
    scene.lightColor = Vec3(1, 1, 1);
    scene.maxDepth   = 5;

    // Hero spheres
    Material redMat(Vec3(0.9f,0.2f,0.1f), 0.1f,0.7f,0.4f,32.0f);
    scene.addSphere(Sphere(Vec3(-1.2f,0.5f,-1), 0.5f, redMat));

    Material glassMat(Vec3(0.95f,0.95f,1.0f), 0.05f,0.2f,0.9f,128.0f, 0.1f,0.9f,1.5f);
    scene.addSphere(Sphere(Vec3(0,0.7f,-1.5f), 0.7f, glassMat));

    Material mirrorMat(Vec3(0.9f,0.9f,0.9f), 0.0f,0.1f,1.0f,256.0f, 1.0f,0.0f,1.0f);
    scene.addSphere(Sphere(Vec3(1.3f,0.4f,-0.8f), 0.4f, mirrorMat));

    Material yellowMat(Vec3(0.95f,0.85f,0.1f), 0.1f,0.7f,0.7f,32.0f);
    scene.addSphere(Sphere(Vec3(0.5f,0.25f,0), 0.25f, yellowMat));

    // Many small spheres for BVH stress
    std::uniform_real_distribution<float> posDist(-6.0f, 6.0f);
    std::uniform_real_distribution<float> colDist(0.2f, 0.9f);
    for (int i = 0; i < 120; ++i) {
        float x = posDist(rng), z = posDist(rng);
        float r = 0.15f + 0.1f * dist(rng);
        Vec3 col(colDist(rng), colDist(rng), colDist(rng));
        Material mat(col, 0.1f,0.7f,0.3f,16.0f);
        scene.addSphere(Sphere(Vec3(x, r, z), r, mat));
    }

    Material floorMat(Vec3(0.8f,0.8f,0.8f), 0.15f,0.6f,0.2f,16.0f);
    scene.addPlane(Plane(Vec3(0,0,0), Vec3(0,1,0), floorMat));

    scene.build();
    printf("Scene: %zu spheres, %zu BVH nodes\n", scene.spheres.size(), scene.bvhNodes.size());

    unsigned char* image = new unsigned char[WIDTH * HEIGHT * 3];

    auto t0 = std::chrono::high_resolution_clock::now();

    for (int y = 0; y < HEIGHT; y++) {
        for (int x = 0; x < WIDTH; x++) {
            Vec3 color(0,0,0);
            for (int s = 0; s < SAMPLES; s++) {
                float u = (2.0f * (x + dist(rng)) / WIDTH  - 1.0f) * halfWidth;
                float v = (1.0f - 2.0f * (y + dist(rng)) / HEIGHT) * halfHeight;
                Vec3 dir = (forward + right * u + camUp * v).normalized();
                color += scene.trace(Ray(cameraPos, dir), scene.maxDepth);
            }
            color = color / (float)SAMPLES;
            int idx = (y * WIDTH + x) * 3;
            image[idx+0] = (unsigned char)(clampf(color.x, 0,1) * 255);
            image[idx+1] = (unsigned char)(clampf(color.y, 0,1) * 255);
            image[idx+2] = (unsigned char)(clampf(color.z, 0,1) * 255);
        }
    }

    double elapsed = std::chrono::duration<double>(
        std::chrono::high_resolution_clock::now() - t0).count();
    printf("Render time: %.2f seconds\n", elapsed);

    int result = stbi_write_png("output.png", WIDTH, HEIGHT, 3, image, WIDTH * 3);
    printf(result ? "Wrote output.png (%dx%d, %d spp)\n" : "Failed to write output.png\n",
           WIDTH, HEIGHT, SAMPLES);
    delete[] image;
    return result ? 0 : 1;
}