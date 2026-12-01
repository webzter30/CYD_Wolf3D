#include <Arduino.h>
#include <Wire.h>
#include <driver/i2s.h>

#if defined(FREENOVE_ES8311_SOUND)

extern "C" void cyd_hw_tone(uint16_t frequency);
extern "C" void cyd_hw_pcm_play_segments_channel(uint8_t channel, const uint8_t **segments, const uint32_t *lengths, uint8_t count);

// Freenove FNK0104AB 2.8-inch ESP32-S3 display board: ES8311 codec.
// These are the board-specific pins from Freenove's music example.
namespace {
constexpr int kAmpEnable = 1;
constexpr int kI2cSda = 16;
constexpr int kI2cScl = 15;
constexpr int kI2cAddress = 0x18;
constexpr int kI2sMclk = 4;
constexpr int kI2sBclk = 5;
constexpr int kI2sDin = 6;
constexpr int kI2sWs = 7;
constexpr int kI2sDout = 8;
constexpr uint32_t kSampleRate = 16000;
constexpr uint32_t kWolfPcmRate = 7000;
constexpr int kChannels = 2;
constexpr int kMaxSegments = 2;
constexpr int kFrameCount = 256;

struct Channel {
  const uint8_t *segments[kMaxSegments] = {};
  uint32_t lengths[kMaxSegments] = {};
  uint8_t segmentCount = 0;
  uint8_t segmentIndex = 0;
  const uint8_t *data = nullptr;
  uint32_t length = 0;
  uint32_t position = 0;
  uint32_t fraction = 0;
  uint8_t volume = 192;
  bool playing = false;
};

constexpr i2s_port_t kI2sPort = I2S_NUM_0;
TaskHandle_t s_audioTask = nullptr;
portMUX_TYPE s_audioMux = portMUX_INITIALIZER_UNLOCKED;
Channel s_channels[kChannels];
bool s_ready = false;
bool s_tonePlaying = false;
uint32_t s_tonePhase = 0;
uint32_t s_toneStep = 0;
uint8_t s_toneVolume = 192;
const uint8_t *s_pcData = nullptr;
uint32_t s_pcLength = 0;
uint32_t s_pcPosition = 0;
uint16_t s_pcTicksLeft = 0;
uint32_t s_pcPhase = 0;
uint32_t s_pcStep = 0;
uint8_t s_pcVolume = 192;
bool s_pcPlaying = false;

bool writeCodec(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(kI2cAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

uint8_t readCodec(uint8_t reg) {
  Wire.beginTransmission(kI2cAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(kI2cAddress, 1) != 1) return 0;
  return Wire.read();
}

bool initCodec() {
  pinMode(kAmpEnable, OUTPUT);
  digitalWrite(kAmpEnable, LOW);
  Wire.begin(kI2cSda, kI2cScl, 400000);

  // Minimal ES8311 playback setup, matching the official Freenove example
  // at 16 kHz / 16-bit stereo with a 4.096 MHz master clock.
  bool ok = writeCodec(0x00, 0x1F);
  delay(20);
  ok &= writeCodec(0x00, 0x00);
  ok &= writeCodec(0x00, 0x80);
  ok &= writeCodec(0x01, 0x3F);
  ok &= writeCodec(0x02, readCodec(0x02) & 0x07);
  ok &= writeCodec(0x03, 0x10);
  ok &= writeCodec(0x04, 0x10);
  ok &= writeCodec(0x05, 0x00);
  ok &= writeCodec(0x06, (readCodec(0x06) & 0xE0) | 0x03);
  ok &= writeCodec(0x07, readCodec(0x07) & 0xC0);
  ok &= writeCodec(0x08, 0xFF);
  ok &= writeCodec(0x09, 0x0C);
  ok &= writeCodec(0x0A, 0x0C);
  ok &= writeCodec(0x0D, 0x01);
  ok &= writeCodec(0x0E, 0x02);
  ok &= writeCodec(0x12, 0x00);
  ok &= writeCodec(0x13, 0x10);
  ok &= writeCodec(0x1C, 0x6A);
  ok &= writeCodec(0x37, 0x08);
  ok &= writeCodec(0x32, 0xD8);  // 85% codec volume
  if (!ok) return false;

  const i2s_config_t config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate = kSampleRate,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = 0,
    .dma_buf_count = 6,
    .dma_buf_len = 240,
    .use_apll = false,
    .tx_desc_auto_clear = true,
    .fixed_mclk = (int)(kSampleRate * 256),
    .mclk_multiple = I2S_MCLK_MULTIPLE_256,
    .bits_per_chan = I2S_BITS_PER_CHAN_16BIT,
  };
  const i2s_pin_config_t pins = {
    .mck_io_num = kI2sMclk, .bck_io_num = kI2sBclk, .ws_io_num = kI2sWs,
    .data_out_num = kI2sDout, .data_in_num = kI2sDin,
  };
  return i2s_driver_install(kI2sPort, &config, 0, nullptr) == ESP_OK && i2s_set_pin(kI2sPort, &pins) == ESP_OK;
}

int16_t nextSampleLocked() {
  if (s_pcPlaying) {
    if (s_pcTicksLeft == 0) {
      if (!s_pcData || s_pcPosition >= s_pcLength) {
        s_pcPlaying = false;
        s_pcData = nullptr;
      } else {
        const uint8_t source = s_pcData[s_pcPosition++];
        s_pcStep = source ? ((uint64_t)(1193180UL / ((uint32_t)source * 60UL)) << 32) / kSampleRate : 0;
        s_pcTicksLeft = (kSampleRate + 70) / 140;
      }
    }
    if (s_pcPlaying) {
      --s_pcTicksLeft;
      if (!s_pcStep) return 0;
      s_pcPhase += s_pcStep;
      const int16_t amp = (int16_t)((int32_t)6000 * s_pcVolume / 192);
      return (s_pcPhase & 0x80000000UL) ? amp : -amp;
    }
  }

  int32_t mixed = 0;
  if (s_tonePlaying) {
    s_tonePhase += s_toneStep;
    const int16_t amp = (int16_t)((int32_t)6500 * s_toneVolume / 192);
    mixed += (s_tonePhase & 0x80000000UL) ? amp : -amp;
  }
  constexpr uint32_t kPcmStep = (kWolfPcmRate << 16) / kSampleRate;
  for (int i = 0; i < kChannels; ++i) {
    Channel &channel = s_channels[i];
    while (channel.playing && (!channel.data || channel.position >= channel.length)) {
      if (channel.segmentIndex + 1 >= channel.segmentCount) {
        channel.playing = false;
        break;
      }
      ++channel.segmentIndex;
      channel.data = channel.segments[channel.segmentIndex];
      channel.length = channel.lengths[channel.segmentIndex];
      channel.position = 0;
      channel.fraction = 0;
    }
    if (channel.playing) {
      mixed += (((int32_t)channel.data[channel.position] - 128) * 256 * channel.volume) / 192;
      channel.fraction += kPcmStep;
      while (channel.fraction >= 0x10000UL) {
        ++channel.position;
        channel.fraction -= 0x10000UL;
      }
    }
  }
  if (mixed > 32767) mixed = 32767;
  if (mixed < -32768) mixed = -32768;
  return (int16_t)mixed;
}

void audioTask(void *) {
  int16_t frames[kFrameCount * 2];
  for (;;) {
    portENTER_CRITICAL(&s_audioMux);
    for (int i = 0; i < kFrameCount; ++i) {
      const int16_t sample = nextSampleLocked();
      frames[i * 2] = sample;
      frames[i * 2 + 1] = sample;
    }
    portEXIT_CRITICAL(&s_audioMux);
    size_t bytesWritten = 0;
    i2s_write(kI2sPort, frames, sizeof(frames), &bytesWritten, portMAX_DELAY);
  }
}

void stopPcmLocked(uint8_t channel) {
  if (channel >= kChannels) return;
  Channel &c = s_channels[channel];
  c.playing = false;
  c.data = nullptr;
  c.length = c.position = c.fraction = 0;
  c.segmentCount = c.segmentIndex = 0;
}
}

extern "C" volatile bool cyd_music_active = false;
extern "C" volatile uint8_t cyd_music_volume = 128;

extern "C" void ensureOplTask(void) {}
extern "C" void cyd_hw_tone_init(void) {
  if (s_ready) return;
  if (!initCodec()) {
    Serial.println("Wolf3D: ES8311 audio init failed");
    return;
  }
  if (xTaskCreatePinnedToCore(audioTask, "wolf_audio", 4096, nullptr, 4, &s_audioTask, 0) != pdPASS) {
    Serial.println("Wolf3D: ES8311 audio task failed");
    i2s_driver_uninstall(kI2sPort);
    return;
  }
  s_ready = true;
  // Audible board check after every fresh boot; it does not affect gameplay.
  cyd_hw_tone(880);
  delay(160);
  cyd_hw_tone(0);
  Serial.println("Wolf3D: ES8311 audio ready");
}
extern "C" uint32_t cyd_hw_millis(void) { return millis(); }
extern "C" void cyd_hw_tone(uint16_t frequency) {
  if (!s_ready && !frequency) return;
  if (!s_ready) { cyd_hw_tone_init(); if (!s_ready) return; }
  portENTER_CRITICAL(&s_audioMux);
  s_tonePlaying = frequency != 0;
  s_tonePhase = 0;
  s_toneStep = frequency ? ((uint64_t)frequency << 32) / kSampleRate : 0;
  portEXIT_CRITICAL(&s_audioMux);
}
extern "C" void cyd_hw_audio_volume_channel(uint8_t channel, uint8_t volume) {
  if (channel >= kChannels) return;
  portENTER_CRITICAL(&s_audioMux);
  s_channels[channel].volume = volume;
  if (channel == 0) { s_toneVolume = volume; s_pcVolume = volume; }
  portEXIT_CRITICAL(&s_audioMux);
}
extern "C" void cyd_hw_pcm_play_channel(uint8_t channel, const uint8_t *data, uint32_t length) {
  const uint8_t *segments[1] = {data}; const uint32_t lengths[1] = {length};
  cyd_hw_pcm_play_segments_channel(channel, segments, lengths, 1);
}
extern "C" void cyd_hw_pcm_play_segments_channel(uint8_t channel, const uint8_t **segments, const uint32_t *lengths, uint8_t count) {
  cyd_hw_tone_init();
  if (!s_ready || channel >= kChannels || !segments || !lengths || !count) return;
  if (count > kMaxSegments) count = kMaxSegments;
  portENTER_CRITICAL(&s_audioMux);
  Channel &c = s_channels[channel];
  for (uint8_t i = 0; i < count; ++i) { c.segments[i] = segments[i]; c.lengths[i] = lengths[i]; }
  c.segmentCount = count; c.segmentIndex = 0; c.data = c.segments[0]; c.length = c.lengths[0];
  c.position = c.fraction = 0; c.playing = c.data && c.length;
  s_tonePlaying = false;
  portEXIT_CRITICAL(&s_audioMux);
}
extern "C" bool cyd_hw_pcm_active_channel(uint8_t channel) { return channel < kChannels && s_channels[channel].playing; }
extern "C" void cyd_hw_pcm_stop_channel(uint8_t channel) { portENTER_CRITICAL(&s_audioMux); stopPcmLocked(channel); portEXIT_CRITICAL(&s_audioMux); }
extern "C" void cyd_hw_pc_speaker_play(const uint8_t *data, uint32_t length) {
  cyd_hw_tone_init(); if (!s_ready || !data || !length) return;
  portENTER_CRITICAL(&s_audioMux);
  s_pcData = data; s_pcLength = length; s_pcPosition = 0; s_pcTicksLeft = 0; s_pcPhase = s_pcStep = 0; s_pcPlaying = true; s_tonePlaying = false;
  portEXIT_CRITICAL(&s_audioMux);
}
extern "C" bool cyd_hw_pc_speaker_active(void) { return s_pcPlaying; }
extern "C" void cyd_hw_pc_speaker_stop(void) { portENTER_CRITICAL(&s_audioMux); s_pcPlaying = false; s_pcData = nullptr; s_pcLength = s_pcPosition = 0; portEXIT_CRITICAL(&s_audioMux); }
extern "C" void cyd_hw_music_clear_buffer(void) {}
extern "C" void cyd_hw_music_volume(uint8_t volume) { cyd_music_volume = volume; }
extern "C" void cyd_hw_music_reset_opl(void) {}
extern "C" void cyd_hw_music_start(const char *, int32_t, int32_t) { cyd_music_active = false; }
extern "C" void cyd_hw_music_stop(void) { cyd_music_active = false; }

#endif
