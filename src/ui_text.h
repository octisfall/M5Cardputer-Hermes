#pragma once

#include <atomic>

extern std::atomic<bool> uiEnglish;

inline const char* tr(const char* ru, const char* en) {
    return uiEnglish.load(std::memory_order_relaxed) ? en : ru;
}

struct UiText {
    const char* ru;
    const char* en;

    const char* get() const { return tr(ru, en); }
};
