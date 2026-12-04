/// @file win32gdi.hpp
/// @date 23/07/2017 23:17:16
/// @author Ambroise Leclerc
/// @brief Windows GDI display driver
//
// Copyright (c) 2017, Ambroise Leclerc
//   All rights reserved.
//
//   Redistribution and use in source and binary forms, with or without
//   modification, are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//   * Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in
//     the documentation and/or other materials provided with the
//     distribution.
//   * Neither the name of the copyright holders nor the names of
//     contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
//  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS 'AS IS'
//  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
//  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
//  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
//  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
//  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
//  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
//  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
//  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
//  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
//  POSSIBILITY OF SUCH DAMAGE.
#pragma once

#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <thread>

#include <etl/drivers/gfx/display.hpp>

namespace etl::gfx {

namespace detail {
/// Bytes in a row of a 24 bits DIB, which is padded to a multiple of 4
constexpr size_t dibStride(uint16_t width) { return (size_t{width} * 3 + 3) / 4 * 4; }
} // namespace detail

template <uint16_t w, uint16_t h>
class Gdi : public std::array<uint8_t, detail::dibStride(w) * h>, public DisplayBase<Gdi<w, h>, w, h> {
    using Base = DisplayBase<Gdi<w, h>, w, h>;

public:
    // std::array also has a fill
    using Base::fill;
    using Base::height;
    using Base::width;

    Gdi(HINSTANCE hInstance, int32_t nCmdShow) : active(false) {
        loopThread = std::thread(&Gdi::messageLoop, this, hInstance, nCmdShow);
    }
    Gdi() = delete;
    Gdi(const Gdi &) = delete;
    Gdi(Gdi &&) = delete;
    ~Gdi() {
        DestroyWindow(windowHandle);
        loopThread.join();
        std::lock_guard<std::mutex> lock(gdiWindowMutex);
        gdiWindow.erase(windowHandle);
    }

    bool isActive() const { return active; }

    // DisplayBase hooks
    void writeWindow(uint16_t x, uint16_t y, uint16_t width, uint16_t height) {
        windowX = x;
        windowY = y;
        windowWidth = width;
        windowHeight = height;
    }

    void writePixel(uint16_t x, uint16_t y, uint8_t r, uint8_t g, uint8_t b) {
        const auto pixel = size_t{x} * 3 + y * detail::dibStride(w);
        (*this)[pixel] = b;
        (*this)[pixel + 1] = g;
        (*this)[pixel + 2] = r;
    }

private:
    std::atomic<bool> active;
    std::thread loopThread;
    HWND windowHandle;
    static std::map<HWND, Gdi<w, h> *> gdiWindow;
    static std::mutex gdiWindowMutex;
    uint16_t windowX, windowY, windowWidth, windowHeight;

    void messageLoop(HINSTANCE hInstance, int32_t nCmdShow) {
        WNDCLASS wc = {CS_HREDRAW | CS_VREDRAW,
                       messageHandler,
                       0,
                       0,
                       hInstance,
                       nullptr,
                       LoadCursor(nullptr, IDC_ARROW),
                       reinterpret_cast<HBRUSH>(COLOR_WINDOW + 1),
                       nullptr,
                       TEXT("ETLGdiWindow")};
        RegisterClass(&wc);
        RECT rect{0, 0, width(), height()};
        AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, false);
        windowHandle = CreateWindow(TEXT("ETLGdiWindow"), TEXT("ETL"), WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, 0,
                                    rect.right - rect.left, rect.bottom - rect.top, 0, 0, hInstance, 0);
        if (windowHandle) {
            {
                std::lock_guard<std::mutex> lock(gdiWindowMutex);
                gdiWindow[windowHandle] = this;
            }
            ShowWindow(windowHandle, nCmdShow);
            UpdateWindow(windowHandle);
            active = true;
            MSG msg;
            while (GetMessage(&msg, nullptr, 0, 0)) {
                TranslateMessage(&msg);
                DispatchMessage(&msg);
            }
            active = false;
        }
    }

    static LRESULT CALLBACK messageHandler(HWND hWnd, UINT message, WPARAM wParam, LPARAM lParam) {
        switch (message) {
        case WM_PAINT: {
            PAINTSTRUCT ps;
            HDC hdc = BeginPaint(hWnd, &ps);
            RECT clientRect;
            GetClientRect(hWnd, &clientRect);
            // A negative height makes the first row of the buffer the top one
            BITMAPINFO bitmapInfo = {{sizeof(BITMAPINFOHEADER), width(), -static_cast<LONG>(height()), 1, 24}};
            std::lock_guard<std::mutex> lock(gdiWindowMutex);
            StretchDIBits(hdc, clientRect.left, clientRect.top, clientRect.right, clientRect.bottom, 0, 0, width(), height(),
                          gdiWindow[hWnd]->data(), &bitmapInfo, DIB_RGB_COLORS, SRCCOPY);
            EndPaint(hWnd, &ps);
        } break;
        case WM_DESTROY: PostQuitMessage(0); break;
        default: return DefWindowProc(hWnd, message, wParam, lParam);
        }
        return 0;
    }
};

template <uint16_t width, uint16_t height> std::map<HWND, Gdi<width, height> *> Gdi<width, height>::gdiWindow;
template <uint16_t width, uint16_t height> std::mutex Gdi<width, height>::gdiWindowMutex;

} // namespace etl::gfx
