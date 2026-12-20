// Minimal Vulkan ICD enumeration probe: dlopen the Intel ICD, create an
// instance through vk_icdGetInstanceProcAddr and enumerate physical devices.
// No GPU submission - only the device setup path ANV runs during enumeration.
// Build: clang -o vk-enum vk-enum.c
// Usage: ./vk-enum [/Library/GPUBundles/nvmtl/libvulkan_intel.dylib]
#include <dlfcn.h>
#include <stdio.h>
#include <string.h>

typedef void *VkInstance;
typedef void *VkPhysicalDevice;
typedef int VkResult;
typedef void (*PFN_vkVoidFunction)(void);

typedef struct VkApplicationInfo {
	int sType; const void *pNext; const char *pApplicationName;
	unsigned applicationVersion; const char *pEngineName; unsigned engineVersion; unsigned apiVersion;
} VkApplicationInfo;
typedef struct VkInstanceCreateInfo {
	int sType; const void *pNext; unsigned flags; const VkApplicationInfo *pApplicationInfo;
	unsigned enabledLayerCount; const char *const *ppEnabledLayerNames;
	unsigned enabledExtensionCount; const char *const *ppEnabledExtensionNames;
} VkInstanceCreateInfo;

typedef PFN_vkVoidFunction (*PFN_vkGetInstanceProcAddr)(VkInstance, const char *);
typedef VkResult (*PFN_vkCreateInstance)(const VkInstanceCreateInfo *, const void *, VkInstance *);
typedef VkResult (*PFN_vkEnumeratePhysicalDevices)(VkInstance, unsigned *, VkPhysicalDevice *);
typedef void (*PFN_vkGetPhysicalDeviceProperties)(VkPhysicalDevice, void *);

int main(int argc, char **argv) {
	const char *lib = argc > 1 ? argv[1] : "/Library/GPUBundles/nvmtl/libvulkan_intel.dylib";
	void *h = dlopen(lib, RTLD_NOW | RTLD_LOCAL);
	if (!h) { fprintf(stderr, "dlopen: %s\n", dlerror()); return 2; }
	PFN_vkGetInstanceProcAddr gipa = (PFN_vkGetInstanceProcAddr)dlsym(h, "vk_icdGetInstanceProcAddr");
	if (!gipa) gipa = (PFN_vkGetInstanceProcAddr)dlsym(h, "vkGetInstanceProcAddr");
	if (!gipa) { fprintf(stderr, "no vk_icdGetInstanceProcAddr\n"); return 2; }
	PFN_vkCreateInstance create = (PFN_vkCreateInstance)gipa(NULL, "vkCreateInstance");
	if (!create) { fprintf(stderr, "no vkCreateInstance\n"); return 2; }
	VkApplicationInfo ai = {0, NULL, "vk-enum", 1, "none", 1, (1u << 22) | (3u << 12)};  // 1.3
	VkInstanceCreateInfo ici = {1, NULL, 0, &ai, 0, NULL, 0, NULL};
	VkInstance inst = NULL;
	VkResult r = create(&ici, NULL, &inst);
	fprintf(stderr, "vkCreateInstance -> %d inst %p\n", r, inst);
	if (r != 0) return 1;
	PFN_vkEnumeratePhysicalDevices enumPd = (PFN_vkEnumeratePhysicalDevices)gipa(inst, "vkEnumeratePhysicalDevices");
	if (!enumPd) { fprintf(stderr, "no vkEnumeratePhysicalDevices\n"); return 2; }
	unsigned n = 0;
	r = enumPd(inst, &n, NULL);
	fprintf(stderr, "vkEnumeratePhysicalDevices(count) -> %d n=%u\n", r, n);
	if (r != 0) return 1;
	VkPhysicalDevice pds[8] = {0};
	if (n > 8) n = 8;
	r = enumPd(inst, &n, pds);
	fprintf(stderr, "vkEnumeratePhysicalDevices(list) -> %d n=%u\n", r, n);
	PFN_vkGetPhysicalDeviceProperties props = (PFN_vkGetPhysicalDeviceProperties)gipa(inst, "vkGetPhysicalDeviceProperties");
	for (unsigned i = 0; i < n && props; i++) {
		char buf[4096];
		memset(buf, 0, sizeof buf);
		props(pds[i], buf);
		// VkPhysicalDeviceProperties: apiVersion, driverVersion, vendorID, deviceID, deviceType, deviceName[256]
		fprintf(stderr, "pdev %u: name '%s' vendor 0x%x device 0x%x\n", i, buf + 20, *(unsigned *)(buf + 8), *(unsigned *)(buf + 12));
	}
	return 0;
}
