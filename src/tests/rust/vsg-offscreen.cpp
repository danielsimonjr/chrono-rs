// Headless check of Chrono's VSG buffer construction, mutable update loop,
// body switch masks and transforms. Use a color-only projection so the raster
// result is independent of the viewer's camera, lighting and GUI.
#include <vsg/all.h>
#include <vsg/vk/SubmitCommands.h>
#include <array>
#include <cassert>
#include <fstream>
#include <iomanip>
#include <iostream>
#include "chrono/assets/ChColor.h"
#include "chrono/core/ChFrame.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "convert.inc"

using namespace chrono;
using Mesh = std::shared_ptr<ChTriangleMeshConnected>;
using Draw = vsg::ref_ptr<vsg::VertexIndexDraw>;
const ChColor default_color(1, 1, 1);

Draw indexed(Mesh mesh) {
#include "indexed.inc"
    return vid;
}
Draw soup(Mesh mesh) {
#include "soup.inc"
    return vid;
}

struct Mutable {
    Mesh trimesh;
    bool mesh_soup = true, dynamic_vertices = true, dynamic_normals = true, dynamic_colors = true;
    vsg::ref_ptr<vsg::vec3Array> vertices, normals;
    vsg::ref_ptr<vsg::vec4Array> colors;
    Mutable(Mesh mesh, Draw draw) : trimesh(mesh) {
        vertices = draw->arrays[0]->data.cast<vsg::vec3Array>();
        normals = draw->arrays[1]->data.cast<vsg::vec3Array>();
        colors = draw->arrays[3]->data.cast<vsg::vec4Array>();
        for (auto i : {0, 1, 3})
            draw->arrays[i]->data->properties.dataVariance = vsg::DYNAMIC_DATA;
    }
};

struct ChVisualSystemVSG {
    enum class ObjectType { BODY, LINK, FEA, OTHER };
    bool m_initialized = true;
    vsg::ref_ptr<vsg::Switch> m_visFixedScene = vsg::Switch::create();
    vsg::ref_ptr<vsg::Switch> m_visMutableScene = vsg::Switch::create();
    std::vector<Mutable> m_def_meshes;
    void SetBodyObjVisibility(bool vis, int tag);
    void update() {
#include "update.inc"
    }
    void add(bool dynamic, int tag, Draw draw, const ChFramed& frame) {
        auto tr = vsg::MatrixTransform::create();
        tr->matrix = vsg::dmat4CH(frame);
        tr->setValue("Type", ObjectType::BODY);
        tr->setValue("Tag", tag);
        tr->addChild(draw);
        (dynamic ? m_visMutableScene : m_visFixedScene)->addChild(true, tr);
    }
};
#include "mask.inc"

constexpr unsigned W = 32, H = 16;
constexpr auto FORMAT = VK_FORMAT_R8G8B8A8_UNORM;
struct Target {
    vsg::ref_ptr<vsg::Image> image, depth;
    bool perspective;
    vsg::ref_ptr<vsg::Framebuffer> fb;
    vsg::ref_ptr<vsg::GraphicsPipeline> pipeline;
    vsg::ref_ptr<vsg::Buffer> readback;

    explicit Target(vsg::Context& c, bool perspective = false) : perspective(perspective) {
        auto device = c.device;
        vsg::AttachmentDescription color{};
        color.format = FORMAT;
        color.samples = VK_SAMPLE_COUNT_1_BIT;
        color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        color.finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        vsg::SubpassDescription sub;
        sub.colorAttachments.push_back({0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL});
        vsg::RenderPass::Attachments attachments{color};
        vsg::SubpassDependency dep{0, VK_SUBPASS_EXTERNAL, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT, 0};
        if (perspective) {
            auto z = color;
            z.format = VK_FORMAT_D32_SFLOAT;
            attachments.push_back(z);
            sub.depthStencilAttachments.push_back({1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL});
            dep.srcStageMask |= VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
            dep.srcAccessMask |= VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
        }
        c.renderPass = vsg::RenderPass::create(device, attachments,
            vsg::RenderPass::Subpasses{sub}, vsg::RenderPass::Dependencies{dep});
        image = vsg::Image::create();
        image->format = FORMAT;
        image->mipLevels = image->arrayLayers = 1;
        image->extent = {W,H,1};
        image->usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
        auto view = vsg::createImageView(device, image, VK_IMAGE_ASPECT_COLOR_BIT);
        vsg::ImageViews views{view};
        if (perspective) {
            depth = vsg::Image::create();
            depth->format = VK_FORMAT_D32_SFLOAT;
            depth->mipLevels = depth->arrayLayers = 1;
            depth->extent = image->extent;
            depth->usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
            views.push_back(vsg::createImageView(device, depth, VK_IMAGE_ASPECT_DEPTH_BIT));
        }
        fb = vsg::Framebuffer::create(c.renderPass, views, W,H,1);
        readback = vsg::createBufferAndMemory(device, W*H*8, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
            VK_SHARING_MODE_EXCLUSIVE, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);

        auto layout = vsg::PipelineLayout::create(vsg::DescriptorSetLayouts{},
            vsg::PushConstantRanges{{VK_SHADER_STAGE_VERTEX_BIT,0,64}});
        vsg::ShaderStages shaders{vsg::ShaderStage::read(VK_SHADER_STAGE_VERTEX_BIT,"main","vert.spv"),
                                  vsg::ShaderStage::read(VK_SHADER_STAGE_FRAGMENT_BIT,"main","frag.spv")};
        auto vertex = vsg::VertexInputState::create();
        vertex->vertexBindingDescriptions = {{0,12,VK_VERTEX_INPUT_RATE_VERTEX}, {3,16,VK_VERTEX_INPUT_RATE_VERTEX}};
        vertex->vertexAttributeDescriptions = {{0,0,VK_FORMAT_R32G32B32_SFLOAT,0}, {1,3,VK_FORMAT_R32G32B32A32_SFLOAT,0}};
        auto raster = vsg::RasterizationState::create();
        raster->cullMode = VK_CULL_MODE_NONE;
        auto blend = vsg::ColorBlendState::create();
        blend->configureAttachments(false);
        vsg::GraphicsPipelineStates states{vertex, vsg::InputAssemblyState::create(),raster,
            vsg::MultisampleState::create(),blend,vsg::ViewportState::create(0,0,W,H)};
        if (perspective)
            states.push_back(vsg::DepthStencilState::create());  // VSG reversed Z, strict greater
        pipeline = vsg::GraphicsPipeline::create(layout,shaders,states);
        pipeline->compile(c);
    }

    void render(vsg::Context& c, ChVisualSystemVSG& scene, std::ostream& out, float scale = 1, vsg::dmat4 camera = {}) {
        auto result = vsg::submitCommandsToQueue(c.commandPool, c.graphicsQueue, [&](vsg::CommandBuffer& cmd) {
            VkClearValue clear[2]{};
            VkRenderPassBeginInfo begin{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
            begin.renderPass = *c.renderPass;
            begin.framebuffer = *fb;
            begin.renderArea.extent = {W,H};
            begin.clearValueCount = perspective ? 2 : 1;
            begin.pClearValues = clear;
            vkCmdBeginRenderPass(cmd,&begin,VK_SUBPASS_CONTENTS_INLINE);
            vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,pipeline->vk(0));
            for (auto group : {scene.m_visFixedScene, scene.m_visMutableScene}) {
                for (const auto& child : group->children) {
                    out << ',' << !!child.mask;
                    if (!child.mask)
                        continue;
                    auto tr = child.node.cast<vsg::MatrixTransform>();
                    vsg::mat4 m(camera * tr->matrix);
                    if (!perspective) {
                        for (int col=0; col<4; ++col) {
                            m[col][0] *= scale;
                            m[col][1] *= scale;
                            m[col][2] = 0;
                        }
                    }
                    vkCmdPushConstants(cmd,pipeline->layout->vk(c.deviceID),VK_SHADER_STAGE_VERTEX_BIT,0,64,m.data());
                    tr->children.at(0).cast<vsg::VertexIndexDraw>()->record(cmd);
                }
            }
            vkCmdEndRenderPass(cmd);
            VkBufferImageCopy copy{};
            copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT,0,0,1};
            copy.imageExtent = {W,H,1};
            vkCmdCopyImageToBuffer(cmd,image->vk(c.deviceID),VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                   readback->vk(c.deviceID),1,&copy);
            if (perspective) {
                copy.imageSubresource.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
                copy.bufferOffset = W*H*4;
                vkCmdCopyImageToBuffer(cmd,depth->vk(c.deviceID),VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                       readback->vk(c.deviceID),1,&copy);
            }
            VkMemoryBarrier barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER,nullptr,
                                     VK_ACCESS_TRANSFER_WRITE_BIT,VK_ACCESS_HOST_READ_BIT};
            vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_HOST_BIT,
                                 0,1,&barrier,0,nullptr,0,nullptr);
        });
        if (result != VK_SUCCESS)
            throw std::runtime_error("render failed");
        auto mem = readback->getDeviceMemory(c.deviceID);
        void* rgba;
        if (mem->map(readback->getMemoryOffset(c.deviceID),W*H*8,0,&rgba) != VK_SUCCESS)
            throw std::runtime_error("readback failed");
        auto* p = static_cast<const uint8_t*>(rgba);
        for (unsigned i = 0; i < W*H; ++i, p += 4)
            out << ',' << (p[0] + 256u*p[1] + 65536u*p[2] + 16777216u*p[3]);
        if (perspective) {
            const float* values = reinterpret_cast<const float*>(p);
            for (unsigned i=0; i<W*H; ++i)
                out << ',' << values[i];
        }
        mem->unmap();
        out << '\n';
    }
};

void dump(Draw draw, int phase, int id, std::ostream& out) {
    auto idx = draw->indices->data.cast<vsg::uintArray>();
    for (unsigned i=0; i<draw->indexCount; ++i) {
        auto k = idx->at(i);
        out << phase << ',' << id << ',' << i << ',' << k;
        for (const auto& array : draw->arrays) {
            auto* ptr = static_cast<const float*>(array->data->dataPointer(k));
            for (size_t j=0; j<array->data->valueSize()/4; ++j)
                out << ',' << ptr[j];
        }
        out << '\n';
    }
}

#include "wave.inc"

// The sloped RGB triangle and a flat orange quad cross in depth. The
// second triangle clips against the near plane from behind the eye.
// The last triangle crosses the far plane and both sides of the viewport.
void cameras(vsg::Context& c) {
    Target target(c,true);
    std::ofstream out("perspective.csv");
    out << std::setprecision(17);
    auto geometry = [](std::vector<ChVector3d> p, ChColor color) {
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        mesh->GetCoordsVertices() = p;
        mesh->GetIndicesVertices() = {{0,1,2}};
        if (p.size()==4)
            mesh->GetIndicesVertices().push_back({2,1,3});
        mesh->GetCoordsColors().assign(p.size(),color);
        return mesh;
    };
    auto slope = geometry({{-2,-1,-2},{4,-2,-4},{0,3,-4}}, {1,1,1});
    slope->GetCoordsColors() = {{1,0,0},{0,1,0},{0,0,1}};
    auto plane = geometry({{-3,-1.5,0},{3,-1.5,0},{-3,1.5,0},{3,1.5,0}}, {1,.5,0});
    auto near_tri = geometry({{-3,-1.25,-2},{2,-1.25,-2},{.375,1,.25}}, {0,1,1});
    auto far_tri = geometry({{-12,.5,-4},{14,.5,-3},{0,11,-12}}, {1,0,1});
    std::array<Draw,4> draws = {indexed(slope), indexed(plane), indexed(near_tri), indexed(far_tri)};
    for (auto& d : draws)
        d->compile(c);
    if (c.record())
        c.waitForCompletion();
    int frame = 0;
    for (int mask : {1,2,3,3,4,8,15,15,15}) {
        // A common displacement below one f32 ulp at this longitude requires
        // composing the view with the model before casting to shader floats.
        const double shift = frame == 8 ? 1000000001. : 0.;
        ChVisualSystemVSG scene;
        for (int j=0; j<4; ++j) {
            int i = frame==3 ? 3-j : j;
            scene.add(false,i,draws[i],ChFramed(ChVector3d(shift,0,i==1 ? -3.25 : 0)));
            scene.SetBodyObjVisibility((mask & (1<<i)) != 0,i);
        }
        const bool moved = frame==7;
        auto eye = moved ? vsg::dvec3(.5,1,.75) : vsg::dvec3(shift,0,0);
        auto view = vsg::LookAt::create(eye,vsg::dvec3(shift,0,-3),vsg::dvec3(0,1,0));
        auto projection = vsg::Perspective::create(moved ? 72. : 90., double(W)/H,1.,9.);
        out << frame;
        target.render(c,scene,out,1,projection->transform()*view->transform());
        ++frame;
    }
}

int main() {
    auto instance = vsg::Instance::create(vsg::Names{},vsg::Names{});
    auto physical = instance->getPhysicalDevice(VK_QUEUE_GRAPHICS_BIT);
    if (!physical)
        return 1;
    std::cerr << physical->getProperties().deviceName << '\n';
    int family = physical->getQueueFamily(VK_QUEUE_GRAPHICS_BIT);
    auto device = vsg::Device::create(physical,vsg::QueueSettings{{family,{1.f}}},vsg::Names{},vsg::Names{});
    vsg::Context c(device);
    c.graphicsQueue = device->getQueue(family);
    c.commandPool = vsg::CommandPool::create(device,family);
    Target target(c);
    auto mesh = std::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices() = {{-.25,-.5,-.25},{.25,-.5,-.25},{-.25,.5,.25},{.25,.5,.25}};
    mesh->GetCoordsColors() = {{1,0,0},{0,1,0},{0,0,1},{1,1,0}};
    mesh->GetCoordsUV() = {{0,0},{1,0},{0,1},{1,1}};
    mesh->GetIndicesVertices() = {{0,1,2},{2,1,3}};
    auto base = mesh->GetCoordsVertices();
    auto rgb = mesh->GetCoordsColors();
    // Hold the indexed shape fixed while two placements share a mutable buffer.
    auto fixed = indexed(mesh);
    auto dynamic = soup(mesh);
    ChVisualSystemVSG scene;
    scene.add(false,10,fixed,ChFramed(ChVector3d(-.625,0,0)));
    scene.add(true,20,dynamic,ChFramed());
    scene.add(true,30,dynamic,ChFramed(ChVector3d(.625,0,0),ChQuaterniond(.5,.5,.5,.5)));
    scene.m_def_meshes.emplace_back(mesh,dynamic);
    std::ofstream pixels("cpp.csv"), data("buffers.csv");
    data << std::setprecision(17);
    for (int i=0; i<6; ++i) {
        if (i==1 || i==4) {
            mesh->GetCoordsVertices()[1].z() = -.125;
            mesh->GetCoordsVertices()[2].z() = .125;
            mesh->GetCoordsColors()[0] = ChColor(0,.5,1);
        }
        if (i==2) scene.SetBodyObjVisibility(false,20);
        if (i==3) scene.SetBodyObjVisibility(false,-1);
        if (i==4) scene.SetBodyObjVisibility(true,30);
        if (i==5) {
            scene.SetBodyObjVisibility(true,-1);
            mesh->GetCoordsVertices() = base;
            mesh->GetCoordsColors() = rgb;
        }
        scene.update();
        fixed->compile(c);
        dynamic->compile(c);
        if (c.record())
            c.waitForCompletion();
        dump(fixed,i,0,data);
        dump(dynamic,i,1,data);
        pixels << i;
        target.render(c,scene,pixels);
    }

    // Same grid and update as demo_VSG_wave, with a deterministic clock.
    std::ofstream wave("wave.csv");
    int n = 51;
    auto trimesh = CreateMesh(10.,n);
    auto u0 = trimesh->GetCoordsVertices();
    auto white = trimesh->GetCoordsColors();
    auto draw = soup(trimesh);
    ChVisualSystemVSG wave_scene;
    wave_scene.add(true, 0, draw, ChFramed());
    wave_scene.m_def_meshes.emplace_back(trimesh,draw);
    for (double time : {-1., 0., 1.25, 2.5, 5., 7.5, 10.25, -1.}) {
        if (time < 0) {
            trimesh->GetCoordsVertices() = u0;
            trimesh->GetCoordsColors() = white;
        } else {
#include "modulate.inc"
        }
        wave_scene.update();
        draw->compile(c);
        if (c.record())
            c.waitForCompletion();
        wave << time;
        target.render(c,wave_scene,wave,0.2f);
    }
    cameras(c);
}
