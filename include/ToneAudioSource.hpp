//================================================================================================
/// @file ToneAudioSource.hpp
///
/// @brief An audio source that plays the tone a client asks for with the Control Audio Signal command
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#ifndef TONE_AUDIO_SOURCE_HPP
#define TONE_AUDIO_SOURCE_HPP

#include "JuceHeader.h"

#include <cstdint>

/// @brief Plays a tone switched on and off a number of times (ISO 11783-6 Control Audio Signal).
/// @details start() and stop() may be called from any thread; a new start() replaces the signal playing.
class ToneAudioSource : public juce::AudioSource
{
public:
	/// @brief Starts a signal, replacing the one playing
	/// @param[in] activations How many times the tone is played, 0 stops the signal
	/// @param[in] frequencyHz The tone frequency in Hz
	/// @param[in] onTimeMs How long each tone is played, in ms
	/// @param[in] offTimeMs The pause between two tones, in ms
	void start(std::uint8_t activations, std::uint16_t frequencyHz, std::uint16_t onTimeMs, std::uint16_t offTimeMs);

	/// @brief Stops the signal playing, if any
	void stop();

	/// @brief Sets the volume of the tone
	/// @param[in] volumePercent 0 to 100
	void set_volume(std::uint8_t volumePercent);

	void prepareToPlay(int samplesPerBlockExpected, double sampleRate) override;
	void releaseResources() override;
	void getNextAudioBlock(const juce::AudioSourceChannelInfo &bufferToFill) override;

private:
	static constexpr double MIN_FREQUENCY_HZ = 20.0;
	static constexpr double MAX_FREQUENCY_HZ = 20000.0;
	static constexpr double RAMP_MS = 2.0; ///< Fade at each end of a tone, so it doesn't click
	static constexpr float FULL_SCALE = 0.5f; ///< Amplitude at 100 % volume

	juce::SpinLock lock; ///< Guards everything below
	double currentSampleRate = 48000.0;
	int remainingActivations = 0; ///< Including the one playing, 0 = silent
	double requestedFrequencyHz = 0.0;
	std::uint16_t requestedOnTimeMs = 0;
	std::uint16_t requestedOffTimeMs = 0;
	int onSamples = 0;
	int cycleSamples = 0;
	int rampSamples = 1;
	int cyclePosition = 0;
	double phase = 0.0;
	double phaseStep = 0.0;
	float gain = FULL_SCALE;

	/// @brief Works out the sample counts for the requested signal at the current sample rate. Caller holds the lock.
	void update_timing();
};

#endif // TONE_AUDIO_SOURCE_HPP
