#include "shared.h"

#define ADDR_LOAD_LAYOUT_COMMON_ARCHIVE 0x035F89D4
#define ADDR_TRASH_ACTOR_MGR_POST_CALC 0x02A17080
#define ADDR_FILE_DEVICE_TRY_LOAD 0x03096C94
#define ADDR_OPERATOR_DELETE_ARRAY 0x0308E6D4
#define ADDR_SAFE_STRING_VTABLE 0x10263910

// LayoutResourceMgr::sInstance, +0x20 is the ui::ArcResourceMgr whose entry list starts at +0
#define LAYOUT_RESOURCE_MGR 0x1047B04C
#define LAYOUT_RESOURCE_MGR_ARCHIVES 0x20
#define ARCHIVE_ENTRY_NODE 0x10
#define ARCHIVE_ENTRY_NAME 0x28
#define ARCHIVE_ENTRY_DATA 0x68
#define SARC_FILE_SIZE 0x08

// sead::FileDeviceMgr::sInstance, +0x20 is the main (content) device
#define FILE_DEVICE_MGR 0x1046C86C
#define FILE_DEVICE_MGR_MAIN_DEVICE 0x20

struct FileLoadArg {
    const char* path;
    uint32 pathVtable;
    uint8* buffer;
    uint32 bufferSize;
    uint32 heap;
    sint32 alignment;
    uint32 bufferSizeAlignment;
    uint32 divSize;
    uint8 assertOnAllocFail;
    uint8 checkFileSize;
    uint16 padding;
    uint32 readSize;
    uint32 roundupSize;
    uint32 needUnload;
};

typedef void (*loadLayoutCommonArchive_t)(uint32 layoutResourceMgr, uint32 heap, uint32 unknown);
typedef uint8* (*fileDeviceTryLoad_t)(uint32 device, FileLoadArg* arg);
typedef void (*operatorDeleteArray_t)(void* buffer);
typedef void (*trashActorMgrPostCalc_t)(uint32 trashActorMgr);

extern "C" void _IMPORT_COREINIT_hook_GuideIconFile(const char* name, const void* data, uint32 size);
extern "C" uint32 _IMPORT_COREINIT_hook_GuideIconRequest(char* path, uint32 capacity);

static const char* const kGuideIconFiles[] = {
    "UI/StockItem/Obj_RemoteBombBall.sbitemico",
    "UI/StockItem/Obj_Magnetglove.sbitemico",
    "UI/StockItem/Obj_StopTimer.sbitemico",
    "UI/StockItem/Obj_IceMaker.sbitemico",
    "UI/StockItem/PlayerStole2.sbitemico",
    "UI/StockItem/Obj_DRStone_Get.sbitemico",
};

static uint32 sGuideIconsSent = 0;
// item icons are 22 KB at most, FSA reads want 64 byte alignment
static uint8 sItemIconBuffer[0x8000] __attribute__((aligned(64)));
static char sItemIconPath[128];

static void sendCommonArchive(void) {
    uint32 layoutResourceMgr = *(uint32*)LAYOUT_RESOURCE_MGR;
    if (layoutResourceMgr == 0) return;
    uint32 archives = readU32((void*)layoutResourceMgr, LAYOUT_RESOURCE_MGR_ARCHIVES);
    if (archives == 0) return;
    for (uint32 node = readU32((void*)archives, 4); node != 0 && node != archives; node = readU32((void*)node, 4)) {
        uint32 entry = node - ARCHIVE_ENTRY_NODE;
        uint32 data = readU32((void*)entry, ARCHIVE_ENTRY_DATA);
        if (data == 0 || !StringsEqual((const char*)(entry + ARCHIVE_ENTRY_NAME), "Common")) continue;
        _IMPORT_COREINIT_hook_GuideIconFile("Layout/Common.sblarc", (const void*)data, readU32((void*)data, SARC_FILE_SIZE));
        return;
    }
}

static void sendItemIcons(uint32 heap) {
    uint32 fileDeviceMgr = *(uint32*)FILE_DEVICE_MGR;
    if (fileDeviceMgr == 0) return;
    uint32 device = readU32((void*)fileDeviceMgr, FILE_DEVICE_MGR_MAIN_DEVICE);
    if (device == 0) return;
    for (uint32 i = 0; i < sizeof(kGuideIconFiles) / sizeof(kGuideIconFiles[0]); i++) {
        FileLoadArg arg;
        memset(&arg, 0, sizeof(arg));
        arg.path = kGuideIconFiles[i];
        arg.pathVtable = ADDR_SAFE_STRING_VTABLE;
        arg.heap = heap;
        uint8* buffer = ((fileDeviceTryLoad_t)ADDR_FILE_DEVICE_TRY_LOAD)(device, &arg);
        if (buffer == nullptr) {
            _IMPORT_COREINIT_hook_GuideIconFile(kGuideIconFiles[i], nullptr, 0);
            continue;
        }
        _IMPORT_COREINIT_hook_GuideIconFile(kGuideIconFiles[i], buffer, arg.readSize);
        if (arg.needUnload != 0)
            ((operatorDeleteArray_t)ADDR_OPERATOR_DELETE_ARRAY)(buffer);
    }
}

// ui::init loads the shared layout archive once at boot, the guide reads its icons and the item icon files right after
extern "C" ATTR_KEEP void vrLoadLayoutCommonArchive(uint32 layoutResourceMgr, uint32 heap, uint32 unknown) {
    ((loadLayoutCommonArchive_t)ADDR_LOAD_LAYOUT_COMMON_ARCHIVE)(layoutResourceMgr, heap, unknown);
    if (sGuideIconsSent == 0) {
        sendCommonArchive();
        sendItemIcons(heap);
        _IMPORT_COREINIT_hook_GuideIconFile(nullptr, nullptr, 0);
    }
    sGuideIconsSent = 1;
}

PATCH_WRITE(0x03411714, "bla vrLoadLayoutCommonArchive");

// GameScene::postCalc, once per frame on the game thread: loads the icon of a newly equipped item when the guide asks for one
extern "C" ATTR_KEEP void vrGuideIconsPostCalc(uint32 trashActorMgr) {
    ((trashActorMgrPostCalc_t)ADDR_TRASH_ACTOR_MGR_POST_CALC)(trashActorMgr);
    if (_IMPORT_COREINIT_hook_GuideIconRequest(sItemIconPath, sizeof(sItemIconPath)) == 0) return;
    uint8* buffer = nullptr;
    FileLoadArg arg;
    memset(&arg, 0, sizeof(arg));
    uint32 fileDeviceMgr = *(uint32*)FILE_DEVICE_MGR;
    uint32 device = fileDeviceMgr != 0 ? readU32((void*)fileDeviceMgr, FILE_DEVICE_MGR_MAIN_DEVICE) : 0;
    if (device != 0) {
        arg.path = sItemIconPath;
        arg.pathVtable = ADDR_SAFE_STRING_VTABLE;
        arg.buffer = sItemIconBuffer;
        arg.bufferSize = sizeof(sItemIconBuffer);
        arg.checkFileSize = 1;
        buffer = ((fileDeviceTryLoad_t)ADDR_FILE_DEVICE_TRY_LOAD)(device, &arg);
    }
    _IMPORT_COREINIT_hook_GuideIconFile(sItemIconPath, buffer, buffer != nullptr ? arg.readSize : 0);
}

PATCH_WRITE(0x02C2D4F4, "bla vrGuideIconsPostCalc");
