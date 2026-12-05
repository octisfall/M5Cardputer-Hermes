#pragma once

#include <Arduino.h>
#include <memory>

enum class ReplyAudioState { Idle, Loading, Playing, Finished, Failed, Cancelled };
bool requestReplyAudio(const String& id);
bool requestLiveVoice(std::unique_ptr<uint8_t[]>&& recording, size_t size);
void printLiveVoicePlaybackStatus();
void beginAudio();
void cancelReplyAudio();
ReplyAudioState replyAudioState();
uint8_t replyAudioLevel();
uint8_t pcmLevel(const int16_t* pcm, size_t count, uint16_t reference);
