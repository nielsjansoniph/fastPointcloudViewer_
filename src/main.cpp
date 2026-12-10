// Fast first person point cloud viewer – entry point: command line, window and ImGui setup, main loop.
// The viewer itself is in Viewer.cpp.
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
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");

    NFD_Init();

    {
        Viewer viewer(window);
        for (const auto& path : startupFiles)
            viewer.loadCloud(path);

        while (!glfwWindowShouldClose(window)){
            glfwPollEvents();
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
