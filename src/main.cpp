// Fast first person point cloud viewer – entry point: command line, window and ImGui setup, main loop.
// The viewer itself is in Viewer.cpp.
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <nfd.h>

#include "UiWidgets.h"
#include "Viewer.h"

#ifndef _WIN32
#include <unistd.h>   // execv
#endif

#ifdef _WIN32
// Laptops with two GPUs: ask the NVIDIA / AMD driver for the dedicated GPU
extern "C" {
__declspec(dllexport) unsigned long NvOptimusEnablement = 1;
__declspec(dllexport) int AmdPowerXpressRequestHighPerformance = 1;
}
#endif

// Linux laptops with NVIDIA PRIME (on-demand) render on the integrated GPU unless asked
// otherwise (102 M points: 2.4 fps on Intel UHD vs. 35 fps on an RTX 4080). The request
// (PRIME render offload) must be set before the OpenGL library is loaded, but it must NOT be
// set when the X server itself runs on the NVIDIA GPU (integrated GPU disabled, docking
// station): then the window stays black. So probe first: create a hidden window, look at the
// renderer, and only if it is not NVIDIA although an NVIDIA driver is loaded, restart this
// program with the offload variables. Skipped with FPCV_INTEGRATED_GPU=1 or if the user set
// the variables already. Must be called after glfwInit; may not return (exec).
static void preferDedicatedGpu(char* argv[])
{
#ifndef _WIN32
    if (std::getenv("FPCV_INTEGRATED_GPU") || std::getenv("__GLX_VENDOR_LIBRARY_NAME")
        || std::getenv("__NV_PRIME_RENDER_OFFLOAD"))
        return;
    std::error_code ec;
    if (!std::filesystem::exists("/proc/driver/nvidia/version", ec))
        return;

    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    GLFWwindow* probe = glfwCreateWindow(64, 64, "probe", nullptr, nullptr);
    glfwDefaultWindowHints();
    if (!probe)
        return;
    glfwMakeContextCurrent(probe);
    auto getString = (const GLubyte* (*)(GLenum))glfwGetProcAddress("glGetString");
    const char* renderer = getString ? (const char*)getString(GL_RENDERER) : nullptr;
    bool onNvidia = renderer && std::strstr(renderer, "NVIDIA");
    glfwMakeContextCurrent(nullptr);
    glfwDestroyWindow(probe);
    if (onNvidia || !renderer)
        return;

    std::cout << "OpenGL runs on " << renderer << ", restarting on the NVIDIA GPU"
              << " (FPCV_INTEGRATED_GPU=1 to stay)" << std::endl;
    glfwTerminate();
    setenv("__NV_PRIME_RENDER_OFFLOAD", "1", 1);
    setenv("__GLX_VENDOR_LIBRARY_NAME", "nvidia", 1);
    execv("/proc/self/exe", argv);
    // exec failed: continue on the integrated GPU
    std::cerr << "Restart failed, staying on the integrated GPU" << std::endl;
    unsetenv("__NV_PRIME_RENDER_OFFLOAD");
    unsetenv("__GLX_VENDOR_LIBRARY_NAME");
    glfwInit();
#else
    (void)argv;
#endif
}

// UI scale: display scaling of the monitor (GLFW content scale, on X11 from Xft.dpi),
// overridable with the environment variable FPCV_UI_SCALE (e.g. 1.5)
static float contentScale(GLFWwindow* window)
{
    if (const char* env = std::getenv("FPCV_UI_SCALE")){
        float s = (float)std::atof(env);
        if (s > 0.25f && s < 8.0f) return s;
    }
    float x = 1.0f, y = 1.0f;
    glfwGetWindowContentScale(window, &x, &y);
    return std::max(1.0f, std::round(std::max(x, y) * 4.0f) / 4.0f);   // steps of 0.25
}

// Rebuilds style and font for a UI scale; must be called outside an ImGui frame
static void applyUiScale(float scale)
{
    UiScale() = scale;
    ImGuiStyle& style = ImGui::GetStyle();
    style = ImGuiStyle();
    ImGui::StyleColorsDark();
    style.ScaleAllSizes(scale);

    ImGuiIO& io = ImGui::GetIO();
    io.Fonts->Clear();
#ifdef _WIN32
    const char* fontFiles[] = {"C:\\Windows\\Fonts\\segoeui.ttf"};
#else
    const char* fontFiles[] = {"/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
                               "/usr/share/fonts/TTF/DejaVuSans.ttf"};
#endif
    ImFont* font = nullptr;
    for (const char* file : fontFiles)
        if (!font && std::filesystem::exists(file))
            font = io.Fonts->AddFontFromFileTTF(file, std::round(15.0f * scale));
    if (!font){   // built-in bitmap-style font
        ImFontConfig config;
        config.SizePixels = std::round(13.0f * scale);
        io.Fonts->AddFontDefault(&config);
    }
    ImGui_ImplOpenGL3_DestroyFontsTexture();
    ImGui_ImplOpenGL3_CreateFontsTexture();
}

static void glfwErrorCallback(int error, const char* description)
{
    std::cerr << "GLFW Error " << error << ": " << description << std::endl;
}

int main(int argc, char* argv[])
{
    // Command line: point cloud files to load at startup
    std::vector<std::string> startupFiles;
    for (int a = 1; a < argc; a++){
        std::string arg = argv[a];
        if (arg == "-h" || arg == "--help"){
            std::cout << "Usage: " << argv[0] << " [cloud.ply|cloud.pcd|cloud.obj ...]\n"
                      << "Loads the given point clouds (.ply, .pcd, or the vertices of an .obj) at startup.\n";
            return 0;
        }
        startupFiles.push_back(arg);
    }

    glfwSetErrorCallback(glfwErrorCallback);
    if (!glfwInit())
        return 1;
    preferDedicatedGpu(argv);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SCALE_TO_MONITOR, GLFW_TRUE);   // window size follows display scaling

    GLFWwindow* window = glfwCreateWindow(1600, 900, "Fast first person point cloud viewer", nullptr, nullptr);
    if (window == nullptr){
        std::cerr << "Failed to create GLFW window" << std::endl;
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);   // vsync
    gladLoadGL();
    std::cout << "OpenGL renderer: " << (const char*)glGetString(GL_RENDERER) << std::endl;

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard | ImGuiConfigFlags_NavEnableGamepad;
    ImGui::GetIO().IniFilename = nullptr;   // no imgui.ini: menu layout depends on the UI scale
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");
    float uiScale = contentScale(window);
    applyUiScale(uiScale);

    NFD_Init();

    {
        Viewer viewer(window);
        for (const auto& path : startupFiles)
            viewer.loadCloud(path);

        while (!glfwWindowShouldClose(window)){
            glfwPollEvents();
            float scale = contentScale(window);   // changes when moved to another monitor (Windows)
            if (scale != uiScale)
                applyUiScale(uiScale = scale);
            viewer.frame();
            viewer.afterRender();   // video capture must happen before the swap
            glfwSwapBuffers(window);
        }
    }

    NFD_Quit();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
