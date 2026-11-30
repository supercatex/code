import torch
import pyaudio
import numpy as np
import wave
import time
import queue
import threading
from faster_whisper import WhisperModel
from ollama import Client
from playsound3 import playsound
#from piper import PiperVoice, SynthesisConfig
from kokoro import KPipeline
import soundfile as sf


class KindaGarten_Audio(object):
    def __init__(self):
        self.vad_model, _ = torch.hub.load(
            repo_or_dir="snakers4/silero-vad",
            model="silero_vad",
            force_reload=False,
            trust_repo=True
        )
        
        self.pre_record_time = 0.5
        self.vad_prob_threshold = 0.5
        self.silence_threshold = 1.0

        self.mic_name = "Respeaker"
        self.input_device_index = 0
        self.sample_rate = 16000
        self.channels = 1
        self.chunk_size = 512
        self.p = pyaudio.PyAudio()
        for i in range(self.p.get_device_count()):
            info = self.p.get_device_info_by_index(i)
            print("INDEX", info["index"], ":", 
                info["name"], info["defaultSampleRate"], info["maxInputChannels"])
            if self.mic_name in info["name"]:
                self.input_device_index = i
                self.sample_rate = info["defaultSampleRate"]
                self.channels = info["maxInputChannels"]
        print("USING INDEX:", self.input_device_index)
        
        self.stream = self.p.open(
            format=pyaudio.paInt16,
            channels=self.channels,
            rate=self.sample_rate,
            input=True,
            input_device_index=self.input_device_index,
            frames_per_buffer=self.chunk_size
        )
        
    def save_wav(self, full_audio, output_path):
        audio_int16 = np.clip(full_audio * 32767, -32768, 32767).astype(np.int16)
        with wave.open(output_path, "wb") as f:
            f.setnchannels(self.channels)
            f.setsampwidth(2)
            f.setframerate(self.sample_rate)
            f.writeframes(audio_int16.tobytes())
        print("Saved.")
        
    def run(self):
        global _audio_queue, _is_speaking
        
        speech_buffer = []
        is_recording = False
        slience_start_time = None

        try:
            while True:
                raw_data = self.stream.read(self.chunk_size, exception_on_overflow=False)
                audio_int16 = np.frombuffer(raw_data, dtype=np.int16)
                audio_float32 = audio_int16.astype(np.float32) / 32768.0
                tensor_chunk = torch.from_numpy(audio_float32)
                
                speech_prob = self.vad_model(tensor_chunk, self.sample_rate).item()
                
                if not is_recording:
                    speech_buffer.append(audio_float32)
                    while len(speech_buffer) > self.sample_rate / self.chunk_size * self.pre_record_time: speech_buffer.pop(0)
                
                if _is_speaking: 
                    speech_buffer = []
                    continue
                
                if speech_prob > self.vad_prob_threshold:
                    if not is_recording:
                        is_recording = True
                        print("Listening...", speech_prob)
                    speech_buffer.append(audio_float32)
                    silence_start_time = None
                else:
                    if is_recording:
                        speech_buffer.append(audio_float32)
                        if silence_start_time is None:
                            silence_start_time = time.time()
                        elif time.time() - silence_start_time > self.silence_threshold:
                            full_audio = np.concatenate(speech_buffer)
                            _audio_queue.put(full_audio)
                            #self.save_wav(full_audio, "output.wav")
                                
                            speech_buffer = []
                            is_recording = False
                            silence_start_time = None
        finally:
            self.stream.stop_stream()
            self.stream.close()
            self.p.terminate()


class KindaGarten_Whisper(object):
    def __init__(self):
        self.whisper_model = WhisperModel("base", device="cpu", compute_type="int8")
    
    def run(self):
        global _audio_queue
        
        
class KindaGarten_Ollama(object):
    def __init__(self, host="http://localhost:11434", system_prompt=None):
        self.client = Client(host=host)
        self.messages = []
        self.model = "gemma4:e2b"
        if system_prompt is not None:
            self.messages.append({
                "role": "system",
                "coontent": system_prompt
            })

    def send_message(self,
                     content: str,
                     name: str = None,
                     stream: bool = False,
                     format=None,
                     options=None,
                     images=None
    ):
        if name is not None:
            content = name + ": " + content

        message = {
            "role": "user",
            "content": content,
            "images": images
        }
        self.messages.append(message)

        response = self.client.chat(
            model=self.model,
            messages=self.messages,
            tools=[],
            think=True,
            stream=stream,
            format=format,
            options=options
        )

        thinking, content, tools = "", "", []
        if stream:
            in_thinking = True
            for chunk in response:
                if chunk.message.thinking:
                    thinking += chunk.message.thinking
                    # print(chunk.message.thinking, end="")
                elif in_thinking:
                    # print("\n")
                    in_thinking = False
                if chunk.message.content:
                    content += chunk.message.content
                    print(chunk.message.content, end="")
                if chunk.message.tool_calls:
                    tools.extend(chunk.message.tool_calls)
            print()
        else:
            thinking = response.message.thinking
            content = response.message.content
            if response.message.tool_calls:
                tools.extend(response.message.tool_calls)

        message = {
            "role": "assistant",
            "thinking": thinking,
            "content": content,
            "tool_calls": tools
        }
        self.messages.append(message)
        return message
        
        
class KindaGarten_Speaker(object):
    def __init__(self, host="http://localhost:11434"):
        self.client = Client(host=host)

        self.is_playing = False
        self.stop_signal = False
        self.queue = []

    def speak(self, text, volume=1.0, scale=1.0, output_path="output.wav"):
        payload = {
            "model": "lfm3-audio:2b",
            "voice": "female-chinese",
            "input": text,
            "speed": 1.0,
            "response_format": "wav"
        }

        with self.client._client.stream("POST", "/v1/audio/speech", json=payload) as response:
            if response.status_code != 200:
                error_detail = response.read().decode("utf-8", errors="ignore")
                print(error_detail)
                return
            with open(output_path, "wb") as f:
                for chunk in response.iter_bytes():
                    f.write(chunk)

        sound_thread = threading.Thread(target=self.playsound, args=(output_path,))
        sound_thread.start()

    def playsound(self, output_path):
        global _is_speaking
        _is_speaking = True
        self.is_playing = True
        sound = playsound(output_path, block=False)
        while sound.is_alive():
            if self.stop_signal:
                self.stop_signal = False
                sound.stop()
                break
        self.is_playing = False
        _is_speaking = False

    def stop(self):
        self.stop_signal = True
        
        

if __name__ == "__main__":
    _audio_queue = queue.Queue()
    _is_speaking = False
    kg_audio = KindaGarten_Audio()
    kg_whisper = KindaGarten_Whisper()
    kg_ollama = KindaGarten_Ollama()
    kg_speaker = KindaGarten_Speaker()
    threading.Thread(target=kg_audio.run, daemon=True).start()
    # threading.Thread(target=kg_whisper.run, daemon=True).start()
    
    while True:
        time.sleep(0.02)
        audio_data = _audio_queue.get()

        segments, _ = kg_whisper.whisper_model.transcribe(
            audio_data,
            language="zh",
            beam_size=5,
            vad_filter=True
        )
        user_text = "".join([seg.text for seg in segments]).strip()
        if len(user_text) <= 1: continue
        print(user_text)
        message = kg_ollama.send_message(user_text)
        print(message["content"])
        kg_speaker.speak(message["content"])
