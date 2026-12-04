//================================================================================================
/// @file ToneAudioSource.cpp
///
/// @brief Plays the tone a client asks for with the Control Audio Signal command
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#include "ToneAudioSource.hpp"

#include <algorithm>
#include <cmath>

void ToneAudioSource::start(std::uint8_t activations, std::uint16_t frequencyHz, std::uint16_t onTimeMs, std::uint16_t offTimeMs)
{
	const juce::SpinLock::ScopedLockType scopedLock(lock);
	requestedFrequencyHz = frequencyHz;
	requestedOnTimeMs = onTimeMs;
	requestedOffTimeMs = offTimeMs;
	remainingActivations = (0 == onTimeMs) ? 0 : activations;
	cyclePosition = 0;
	phase = 0.0;
	update_timing();
}

void ToneAudioSource::stop()
{
	const juce::SpinLock::ScopedLockType scopedLock(lock);
	remainingActivations = 0;
}

void ToneAudioSource::set_volume(std::uint8_t volumePercent)
{
	const juce::SpinLock::ScopedLockType scopedLock(lock);
	gain = FULL_SCALE * static_cast<float>(std::min<std::uint8_t>(volumePercent, 100)) / 100.0f;
}

void ToneAudioSource::prepareToPlay(int, double sampleRate)
{
	const juce::SpinLock::ScopedLockType scopedLock(lock);
	if (sampleRate > 0.0)
	{
		currentSampleRate = sampleRate;
	}
	update_timing();
}

void ToneAudioSource::releaseResources()
{
}

void ToneAudioSource::getNextAudioBlock(const juce::AudioSourceChannelInfo &bufferToFill)
{
	bufferToFill.clearActiveBufferRegion();

	const juce::SpinLock::ScopedLockType scopedLock(lock);
	if (remainingActivations > 0)
	{
		auto *buffer = bufferToFill.buffer;
		const int channels = buffer->getNumChannels();

		for (int i = 0; (i < bufferToFill.numSamples) && (remainingActivations > 0); i++)
		{
			if (cyclePosition < onSamples)
			{
				// short fade in and out, so each tone starts and ends without a click
				const int fromEdge = std::min(cyclePosition, onSamples - 1 - cyclePosition);
				const float ramp = std::min(1.0f, static_cast<float>(fromEdge) / static_cast<float>(rampSamples));
				const float sample = static_cast<float>(std::sin(phase)) * gain * ramp;
				phase += phaseStep;
				if (phase >= juce::MathConstants<double>::twoPi)
				{
					phase -= juce::MathConstants<double>::twoPi;
				}

				for (int channel = 0; channel < channels; channel++)
				{
					buffer->setSample(channel, bufferToFill.startSample + i, sample);
				}
			}

			cyclePosition++;
			if (cyclePosition >= cycleSamples)
			{
				cyclePosition = 0;
				phase = 0.0;
				remainingActivations--;
			}
		}
	}
}

void ToneAudioSource::update_timing()
{
	const double nyquistLimit = currentSampleRate / 2.0 - 1.0;
	const double frequency = std::clamp(requestedFrequencyHz, MIN_FREQUENCY_HZ, std::min(MAX_FREQUENCY_HZ, nyquistLimit));

	phaseStep = juce::MathConstants<double>::twoPi * frequency / currentSampleRate;
	onSamples = static_cast<int>(currentSampleRate * requestedOnTimeMs / 1000.0);
	cycleSamples = std::max(1, onSamples + static_cast<int>(currentSampleRate * requestedOffTimeMs / 1000.0));
	rampSamples = std::max(1, std::min(static_cast<int>(currentSampleRate * RAMP_MS / 1000.0), onSamples / 2));
}
