
#include <windows.h>
#include <dshow.h>
#include <dvdmedia.h>
#include <algorithm>
#include <cmath>
#include <set>
#include <tuple>

template<class T> struct Com {
    T* p = nullptr;
    ~Com() { if (p) p->Release(); }
    T** out() { return &p; }
};

using Mode = std::tuple<int,int,int,int>;
struct UvcMode { int width, height, fps, format; };

static IBaseFilter* find_device(int index) {
    Com<ICreateDevEnum> devices;
    if (FAILED(CoCreateInstance(CLSID_SystemDeviceEnum, nullptr, CLSCTX_INPROC_SERVER,
                               IID_ICreateDevEnum, reinterpret_cast<void**>(devices.out())))) return nullptr;
    Com<IEnumMoniker> names;
    if (devices.p->CreateClassEnumerator(CLSID_VideoInputDeviceCategory, names.out(), 0) != S_OK) return nullptr;
    if (index && names.p->Skip(index) != S_OK) return nullptr;
    Com<IMoniker> device;
    if (names.p->Next(1, device.out(), nullptr) != S_OK) return nullptr;
    IBaseFilter* filter = nullptr;
    device.p->BindToObject(nullptr, nullptr, IID_IBaseFilter, reinterpret_cast<void**>(&filter));
    return filter;
}

static int read_modes(int index, UvcMode* output, int capacity) {
    Com<IBaseFilter> device;
    device.p = find_device(index);
    if (!device.p) return -2;
    Com<IGraphBuilder> graph;
    Com<ICaptureGraphBuilder2> capture;
    if (FAILED(CoCreateInstance(CLSID_FilterGraph,nullptr,CLSCTX_INPROC_SERVER,IID_IGraphBuilder,
                               reinterpret_cast<void**>(graph.out()))) ||
        FAILED(CoCreateInstance(CLSID_CaptureGraphBuilder2,nullptr,CLSCTX_INPROC_SERVER,IID_ICaptureGraphBuilder2,
                               reinterpret_cast<void**>(capture.out()))) ||
        FAILED(capture.p->SetFiltergraph(graph.p)) ||
        FAILED(graph.p->AddFilter(device.p,L"Selected capture device"))) return -3;
    Com<IAMStreamConfig> config;
    if (FAILED(capture.p->FindInterface(&PIN_CATEGORY_CAPTURE,&MEDIATYPE_Video,device.p,IID_IAMStreamConfig,
                                       reinterpret_cast<void**>(config.out())))) return -3;
    int count=0, length=0;
    if (FAILED(config.p->GetNumberOfCapabilities(&count,&length)) ||
        length!=sizeof(VIDEO_STREAM_CONFIG_CAPS)) return -3;
    std::set<Mode> modes;
    for (int i=0;i<count;++i) {
        AM_MEDIA_TYPE* media=nullptr;
        VIDEO_STREAM_CONFIG_CAPS caps={};
        if (FAILED(config.p->GetStreamCaps(i,&media,reinterpret_cast<BYTE*>(&caps))) || !media) continue;
        int format=media->subtype==MEDIASUBTYPE_MJPG ? 1 : (media->subtype==MEDIASUBTYPE_YUY2 ? 2 : 0);
        BITMAPINFOHEADER* bitmap=nullptr;
        REFERENCE_TIME interval=0;
        if (media->formattype==FORMAT_VideoInfo && media->cbFormat>=sizeof(VIDEOINFOHEADER)) {
            auto* info=reinterpret_cast<VIDEOINFOHEADER*>(media->pbFormat);
            bitmap=&info->bmiHeader; interval=info->AvgTimePerFrame;
        } else if (media->formattype==FORMAT_VideoInfo2 && media->cbFormat>=sizeof(VIDEOINFOHEADER2)) {
            auto* info=reinterpret_cast<VIDEOINFOHEADER2*>(media->pbFormat);
            bitmap=&info->bmiHeader; interval=info->AvgTimePerFrame;
        }
        if (bitmap && interval>0) {
            int width=bitmap->biWidth, height=std::abs(bitmap->biHeight);
            int fps=static_cast<int>(std::lround(1e7/interval));
            if (width>=320 && width<=8192 && height>=240 && height<=8192 && width%2==0 &&
                height%2==0 && fps>=1 && fps<=240) modes.emplace(width,height,fps,format);
        }
        if (media->pUnk) media->pUnk->Release();
        CoTaskMemFree(media->pbFormat);
        CoTaskMemFree(media);
    }
    int n=0;
    for (const auto& mode:modes) {
        if (n==capacity) break;
        std::tie(output[n].width,output[n].height,output[n].fps,output[n].format)=mode;
        ++n;
    }
    return n;
}

extern "C" __declspec(dllexport) int smm_uvc_modes(int index,UvcMode* output,int capacity) {
    auto status=CoInitializeEx(nullptr,COINIT_MULTITHREADED);
    if (FAILED(status)) return -1;
    int result=-3;
    try { result=read_modes(index,output,capacity); } catch (...) {}
    CoUninitialize();
    return result;
}
