import asyncio
import queue
import threading
import time
import wave

import numpy as np
import pyaudio
import torch
from aiohttp import web
from faster_whisper import WhisperModel
from ollama import Client
from playsound3 import playsound


_audio_queue = None
_speak_queue = None
_is_speaking = False
_kg_face = None


def set_face_state(state, text=None):
    global _kg_face
    if _kg_face is not None:
        _kg_face.set_state(state, text=text)


class KindaGarten_WebFace(object):
    def __init__(self, host="0.0.0.0", port=8080):
        self.host = host
        self.port = port
        self.current_state = "idle"
        self.current_text = ""
        self.clients = set()
        self.loop = None

    HTML_PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>KindaGarten Robot Cat</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body {
      background: #0b0f17;
      color: #e2e8f0;
      font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
      display: flex;
      align-items: center;
      justify-content: center;
      min-height: 100vh;
      overflow: hidden;
    }
    canvas {
      max-width: 100vw;
      max-height: 100vh;
      display: block;
    }
  </style>
</head>
<body>
  <canvas id="catCanvas" width="640" height="480"></canvas>
  <script>
    const canvas = document.getElementById("catCanvas");
    const ctx = canvas.getContext("2d");

    let state = "idle";
    let spokenText = "";
    let blink = false;
    let blinkAmount = 0;
    let mouthOpenness = 0;
    let pupilX = 0;
    let pupilY = 0;
    let headTilt = 0;
    let headBob = 0;
    let earTwitchL = 0;
    let earTwitchR = 0;

    let lastBlink = performance.now();
    let nextBlinkDelay = 3000;
    let lastTwitch = performance.now();
    let targetPupilX = 0;
    let targetPupilY = 0;
    let lastLookChange = performance.now();
    let lastFrame = performance.now();

    function lerp(a, b, t) {
      return a + (b - a) * Math.min(1, Math.max(0, t));
    }

    function connectWS() {
      const proto = location.protocol === "https:" ? "wss" : "ws";
      const ws = new WebSocket(`${proto}://${location.host}/ws`);
      ws.onmessage = (event) => {
        try {
          const data = JSON.parse(event.data);
          if (data.state) {
            state = data.state;
            lastLookChange = 0;
          }
          if (typeof data.text === "string") {
            spokenText = data.text;
          }
        } catch (_) {}
      };
      ws.onclose = () => setTimeout(connectWS, 1000);
      ws.onerror = () => ws.close();
    }
    connectWS();

    function wrapText(text, maxWidth) {
      if (!text) return [];
      const words = text.split(/\s+/);
      const lines = [];
      let current = "";
      for (const word of words) {
        const test = current ? `${current} ${word}` : word;
        if (ctx.measureText(test).width <= maxWidth) {
          current = test;
        } else {
          if (current) lines.push(current);
          current = word;
        }
      }
      if (current) lines.push(current);
      return lines.slice(-3);
    }

    function updateAnimation(now) {
      const dt = Math.min(0.05, (now - lastFrame) / 1000);
      lastFrame = now;

      if (!blink && now - lastBlink > nextBlinkDelay) {
        blink = true;
        lastBlink = now;
        nextBlinkDelay = Math.random() < 0.25 ? 240 : 2400 + Math.random() * 2600;
      } else if (blink && now - lastBlink > 130) {
        blink = false;
        lastBlink = now;
      }
      blinkAmount = lerp(blinkAmount, blink ? 1 : 0, dt * 22);

      if (now - lastTwitch > 900 + Math.random() * 1600) {
        lastTwitch = now;
        const moodBoost = state === "listening" ? 1.5 : 1.0;
        earTwitchL = (Math.random() - 0.5) * 10 * moodBoost;
        earTwitchR = (Math.random() - 0.5) * 10 * moodBoost;
      }
      earTwitchL = lerp(earTwitchL, 0, dt * 8);
      earTwitchR = lerp(earTwitchR, 0, dt * 8);

      if (now - lastLookChange > (state === "thinking" ? 850 : 1800)) {
        lastLookChange = now;
        if (state === "thinking") {
          targetPupilX = (Math.random() > 0.5 ? 1 : -1) * 9;
          targetPupilY = -7 + (Math.random() - 0.5) * 4;
        } else if (state === "listening") {
          targetPupilX = (Math.random() - 0.5) * 4;
          targetPupilY = -2;
        } else if (state === "speaking") {
          targetPupilX = (Math.random() - 0.5) * 6;
          targetPupilY = (Math.random() - 0.5) * 4;
        } else {
          targetPupilX = (Math.random() - 0.5) * 10;
          targetPupilY = (Math.random() - 0.5) * 6;
        }
      }
      pupilX = lerp(pupilX, targetPupilX, dt * 7);
      pupilY = lerp(pupilY, targetPupilY, dt * 7);

      const targetTilt =
        state === "thinking"
          ? Math.sin(now * 0.0022) * 0.11 + 0.08
          : state === "listening"
          ? Math.sin(now * 0.004) * 0.04
          : state === "speaking"
          ? Math.sin(now * 0.011) * 0.05
          : Math.sin(now * 0.0018) * 0.03;

      const targetBob =
        state === "speaking"
          ? Math.abs(Math.sin(now * 0.012)) * -10
          : state === "listening"
          ? Math.sin(now * 0.006) * -5
          : Math.sin(now * 0.0025) * -3;

      headTilt = lerp(headTilt, targetTilt, dt * 9);
      headBob = lerp(headBob, targetBob, dt * 10);

      if (state === "speaking") {
        const waveA = Math.abs(Math.sin(now * 0.013));
        const waveB = 0.5 + 0.5 * Math.cos(now * 0.023);
        const targetMouth = Math.min(1, waveA * 0.85 * waveB + 0.12);
        mouthOpenness = lerp(mouthOpenness, targetMouth, dt * 18);
      } else {
        mouthOpenness = lerp(mouthOpenness, 0, dt * 16);
      }
    }

    function drawCat(now) {
      updateAnimation(now);

      ctx.fillStyle = "#0b0f17";
      ctx.fillRect(0, 0, canvas.width, canvas.height);

      const cx = canvas.width / 2;
      const cy = canvas.height / 2 + 4 + headBob;
      const earLift = state === "listening" ? -20 : state === "thinking" ? -8 : 0;

      ctx.save();
      ctx.translate(cx, cy);
      ctx.rotate(headTilt);

      // Left & right ears
      ctx.fillStyle = "#1e293b";
      ctx.strokeStyle = "#6ee7b7";
      ctx.lineWidth = 4;

      ctx.beginPath();
      ctx.moveTo(-140, -65);
      ctx.lineTo(-155 + earTwitchL, -165 + earLift + earTwitchL * 0.5);
      ctx.lineTo(-65, -115);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      ctx.beginPath();
      ctx.moveTo(140, -65);
      ctx.lineTo(155 + earTwitchR, -165 + earLift + earTwitchR * 0.5);
      ctx.lineTo(65, -115);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      // Inner ears
      ctx.fillStyle = "#f472b6";
      ctx.beginPath();
      ctx.moveTo(-128, -78);
      ctx.lineTo(-140 + earTwitchL, -145 + earLift + earTwitchL * 0.5);
      ctx.lineTo(-80, -112);
      ctx.closePath();
      ctx.fill();

      ctx.beginPath();
      ctx.moveTo(128, -78);
      ctx.lineTo(140 + earTwitchR, -145 + earLift + earTwitchR * 0.5);
      ctx.lineTo(80, -112);
      ctx.closePath();
      ctx.fill();

      // Head
      ctx.fillStyle = "#172033";
      ctx.strokeStyle = state === "listening" ? "#38bdf8" : "#6ee7b7";
      ctx.lineWidth = 4;
      ctx.beginPath();
      ctx.ellipse(0, 0, 160, 125, 0, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      if (state === "speaking" || state === "listening") {
        ctx.fillStyle = "rgba(244, 114, 182, 0.22)";
        ctx.beginPath();
        ctx.ellipse(-98, 22, 22, 12, 0, 0, Math.PI * 2);
        ctx.ellipse(98, 22, 22, 12, 0, 0, Math.PI * 2);
        ctx.fill();
      }

      // Eyes
      const eyeY = -26 + (state === "thinking" ? -8 : 0);
      const eyeOffsetX = 62;
      const eyeR = state === "listening" ? 26 : 21;

      for (const side of [-1, 1]) {
        const ex = side * eyeOffsetX;
        const openHeight = Math.max(2, eyeR * (1 - blinkAmount));

        ctx.fillStyle = "#090d16";
        ctx.strokeStyle = "#38bdf8";
        ctx.lineWidth = 4;
        ctx.beginPath();
        ctx.ellipse(ex, eyeY, eyeR, openHeight, 0, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();

        if (blinkAmount < 0.75) {
          const px = ex + pupilX;
          const py = eyeY + pupilY * (1 - blinkAmount * 0.5);
          const pr = Math.max(2, 8.5 * (1 - blinkAmount * 0.6));

          ctx.fillStyle = "#e0f2fe";
          ctx.beginPath();
          ctx.arc(px, py, pr, 0, Math.PI * 2);
          ctx.fill();

          ctx.fillStyle = "#ffffff";
          ctx.beginPath();
          ctx.arc(px - 3, py - 3, Math.max(1.5, pr * 0.35), 0, Math.PI * 2);
          ctx.fill();
        }
      }

      // Nose
      const noseY = 16;
      ctx.fillStyle = "#f472b6";
      ctx.beginPath();
      ctx.moveTo(-12, noseY - 7);
      ctx.lineTo(12, noseY - 7);
      ctx.lineTo(0, noseY + 8);
      ctx.closePath();
      ctx.fill();

      // Mouth
      const mouthY = 34;
      if (mouthOpenness > 0.05) {
        const ry = 4 + mouthOpenness * 16;
        const rx = 14 + mouthOpenness * 10;
        ctx.fillStyle = "#fb7185";
        ctx.strokeStyle = "#fda4af";
        ctx.lineWidth = 3;
        ctx.beginPath();
        ctx.ellipse(0, mouthY + 8 + mouthOpenness * 4, rx, ry, 0, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      } else if (state === "thinking") {
        ctx.strokeStyle = "#e2e8f0";
        ctx.lineWidth = 4;
        ctx.beginPath();
        ctx.moveTo(-28, mouthY + 10);
        ctx.lineTo(28, mouthY + 4);
        ctx.stroke();
      } else {
        ctx.strokeStyle = "#e2e8f0";
        ctx.lineWidth = 4;
        ctx.beginPath();
        ctx.arc(-17, mouthY + 2, 17, 0.1 * Math.PI, 0.9 * Math.PI);
        ctx.stroke();
        ctx.beginPath();
        ctx.arc(17, mouthY + 2, 17, 0.1 * Math.PI, 0.9 * Math.PI);
        ctx.stroke();
      }

      // Whiskers
      const whiskWave =
        state === "speaking"
          ? Math.sin(now * 0.015) * 6
          : state === "listening"
          ? Math.sin(now * 0.007) * 3
          : Math.sin(now * 0.003) * 1.5;

      ctx.strokeStyle = "#94a3b8";
      ctx.lineWidth = 3;
      for (const side of [-1, 1]) {
        for (const dy of [-8, 6, 20]) {
          ctx.beginPath();
          ctx.moveTo(side * 105, 8 + dy);
          ctx.lineTo(side * 190, 4 + dy + side * 5 + whiskWave * side);
          ctx.stroke();
        }
      }

      ctx.restore();

      // Status text at top
      ctx.fillStyle = "#6ee7b7";
      ctx.font = "bold 18px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";
      ctx.textAlign = "center";
      ctx.fillText(`STATE: ${state.toUpperCase()}`, cx, 32);

      // Spoken text at bottom
      if (spokenText) {
        ctx.font = "bold 16px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";
        const lines = wrapText(spokenText, canvas.width - 60);
        const lineHeight = 22;
        const startY = canvas.height - 16 - (lines.length - 1) * lineHeight;

        ctx.fillStyle = "#f8fafc";
        lines.forEach((line, idx) => {
          ctx.fillText(line, cx, startY + idx * lineHeight);
        });
      }

      requestAnimationFrame(drawCat);
    }

    requestAnimationFrame(drawCat);
  </script>
</body>
</html>"""

    async def index_handler(self, request):
        return web.Response(text=self.HTML_PAGE, content_type="text/html")

    async def ws_handler(self, request):
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        self.clients.add(ws)
        await ws.send_json({"state": self.current_state, "text": self.current_text})
        try:
            async for _ in ws:
                pass
        finally:
            self.clients.discard(ws)
        return ws

    async def _broadcast_state(self, new_state, text=None):
        self.current_state = new_state
        if text is not None:
            self.current_text = text
        payload = {"state": self.current_state, "text": self.current_text}
        dead = []
        for ws in list(self.clients):
            try:
                await ws.send_json(payload)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.clients.discard(ws)

    def set_state(self, new_state, text=None):
        if self.loop is not None and not self.loop.is_closed():
            asyncio.run_coroutine_threadsafe(
                self._broadcast_state(new_state, text=text), self.loop
            )

    def run(self):
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)

        app = web.Application()
        app.router.add_get("/", self.index_handler)
        app.router.add_get("/ws", self.ws_handler)

        runner = web.AppRunner(app)
        self.loop.run_until_complete(runner.setup())
        site = web.TCPSite(runner, self.host, self.port)
        self.loop.run_until_complete(site.start())
        print(f"Web cat face running at http://{self.host}:{self.port}")
        self.loop.run_forever()


class KindaGarten_Audio(object):
    def __init__(self):
        self.vad_model, _ = torch.hub.load(
            repo_or_dir="snakers4/silero-vad",
            model="silero_vad",
            force_reload=False,
            trust_repo=True,
        )

        self.pre_record_time = 0.5
        self.vad_prob_threshold = 0.7
        self.silence_threshold = 1.0
        self.min_rms_threshold = 0.1

        self.mic_name = "Respeaker"
        self.input_device_index = 0
        self.sample_rate = 16000
        self.channels = 1
        self.chunk_size = 512
        self.p = pyaudio.PyAudio()
        for i in range(self.p.get_device_count()):
            info = self.p.get_device_info_by_index(i)
            print(
                "INDEX",
                info["index"],
                ":",
                info["name"],
                info["defaultSampleRate"],
                info["maxInputChannels"],
            )
            if self.mic_name in info["name"]:
                self.input_device_index = i
                self.sample_rate = int(info["defaultSampleRate"])
                self.channels = int(info["maxInputChannels"])
        print("USING INDEX:", self.input_device_index)

        self.stream = self.p.open(
            format=pyaudio.paInt16,
            channels=self.channels,
            rate=self.sample_rate,
            input=True,
            input_device_index=self.input_device_index,
            frames_per_buffer=self.chunk_size,
        )

    def save_wav(self, full_audio, output_path):
        audio_int16 = np.clip(full_audio * 32767, -32768, 32767).astype(np.int16)
        with wave.open(output_path, "wb") as f:
            f.setnchannels(1)
            f.setsampwidth(2)
            f.setframerate(self.sample_rate)
            f.writeframes(audio_int16.tobytes())
        print("Saved.")

    def run(self):
        global _audio_queue, _is_speaking

        speech_buffer = []
        is_recording = False
        silence_start_time = None

        try:
            while True:
                raw_data = self.stream.read(self.chunk_size, exception_on_overflow=False)
                audio_int16 = np.frombuffer(raw_data, dtype=np.int16)
                if self.channels > 1:
                    audio_int16 = audio_int16.reshape(-1, self.channels)[:, 0]

                audio_float32 = audio_int16.astype(np.float32) / 32768.0
                rms = float(np.sqrt(np.mean(np.square(audio_float32)))) if audio_float32.size else 0.0

                tensor_chunk = torch.from_numpy(audio_float32)
                speech_prob = self.vad_model(tensor_chunk, self.sample_rate).item()

                if _is_speaking:
                    if is_recording:
                        set_face_state("idle", text="")
                    speech_buffer = []
                    is_recording = False
                    silence_start_time = None
                    continue

                if not is_recording:
                    speech_buffer.append(audio_float32)
                    max_pre = int(self.sample_rate / self.chunk_size * self.pre_record_time)
                    while len(speech_buffer) > max_pre:
                        speech_buffer.pop(0)

                    if speech_prob > self.vad_prob_threshold and rms >= self.min_rms_threshold:
                        is_recording = True
                        silence_start_time = None
                        set_face_state("listening")
                        print(f"Listening... prob={speech_prob:.2f}, rms={rms:.4f}")
                else:
                    speech_buffer.append(audio_float32)
                    is_loud_or_speech = (speech_prob > self.vad_prob_threshold) or (rms >= self.min_rms_threshold * 0.7)
                    if is_loud_or_speech:
                        silence_start_time = None
                    else:
                        if silence_start_time is None:
                            silence_start_time = time.time()
                        elif time.time() - silence_start_time > self.silence_threshold:
                            full_audio = np.concatenate(speech_buffer)
                            _audio_queue.put(full_audio)
                            set_face_state("idle")

                            speech_buffer = []
                            is_recording = False
                            silence_start_time = None
        finally:
            self.stream.stop_stream()
            self.stream.close()
            self.p.terminate()


class KindaGarten_Whipser(object):
    def __init__(self):
        self.model = WhisperModel("base", device="cpu", compute_type="int8")

    def transcribe(self, audio_data, lang="en"):
        segments, _ = self.model.transcribe(
            audio_data,
            language=lang,
            beam_size=5,
            vad_filter=True,
            condition_on_previous_text=True,
            no_speech_threshold=0.65,
        )
        res = "".join([seg.text for seg in segments if seg.no_speech_prob <= 0.6 and seg.avg_logprob >= -1.0]).strip()
        return res


class KindaGarten_Speaker(object):
    def __init__(self, host="http://localhost:11434"):
        self.client = Client(host=host)
        self.is_playing = False
        self.stop_signal = False
        self.index = 0

    def speak(self, text, volume=1.0, scale=1.0, output_path="output.wav"):
        global _speak_queue
        if not text:
            return

        for txt in text.split("\n"):
            txt = txt.strip()
            if not txt:
                continue

            line_path = f"{self.index}_{output_path}"
            self.index = (self.index + 1) % 10

            payload = {
                "model": "lfm3-audio:2b",
                "voice": "female-chinese",
                "input": txt,
                "speed": 1.0,
                "response_format": "wav",
            }

            with self.client._client.stream("POST", "/v1/audio/speech", json=payload) as response:
                if response.status_code != 200:
                    error_detail = response.read().decode("utf-8", errors="ignore")
                    print(error_detail)
                    continue

                with open(line_path, "wb") as f:
                    for chunk in response.iter_bytes():
                        if chunk:
                            f.write(chunk)

            _speak_queue.put((line_path, txt))

    def run(self):
        global _speak_queue

        while True:
            time.sleep(0.02)
            speak_item = _speak_queue.get()
            if isinstance(speak_item, tuple):
                line_path, txt = speak_item
            else:
                line_path, txt = speak_item, ""
            self.playsound(output_path=line_path, spoken_text=txt)

    def playsound(self, output_path=None, spoken_text=""):
        global _is_speaking
        _is_speaking = True
        self.is_playing = True
        set_face_state("speaking", text=spoken_text)

        try:
            if output_path is not None:
                sound = playsound(output_path, block=False)
                while sound.is_alive():
                    if self.stop_signal:
                        self.stop_signal = False
                        sound.stop()
                        break
                    time.sleep(0.02)
        finally:
            self.is_playing = False
            _is_speaking = False
            set_face_state("idle", text="")

    def stop(self):
        self.stop_signal = True


class KindaGarten_Ollama(object):
    def __init__(self, host="http://localhost:11434", system_prompt=None):
        self.client = Client(host=host)
        self.messages = []
        self.model = "gemma4:e2b"
        if system_prompt is not None:
            self.messages.append({
                "role": "system",
                "content": system_prompt,
            })

    def send_message(
        self,
        content: str,
        name: str = None,
        stream: bool = False,
        format=None,
        options=None,
        images=None,
    ):
        if name is not None:
            content = name + ": " + content

        message = {
            "role": "user",
            "content": content,
            "images": images,
        }
        self.messages.append(message)

        response = self.client.chat(
            model=self.model,
            messages=self.messages,
            tools=[],
            think=True,
            stream=stream,
            format=format,
            options=options,
        )

        thinking, content_out, tools = "", "", []
        if stream:
            in_thinking = True
            for chunk in response:
                if chunk.message.thinking:
                    thinking += chunk.message.thinking
                elif in_thinking:
                    in_thinking = False
                if chunk.message.content:
                    content_out += chunk.message.content
                    print(chunk.message.content, end="")
                if chunk.message.tool_calls:
                    tools.extend(chunk.message.tool_calls)
            print()
        else:
            thinking = response.message.thinking
            content_out = response.message.content
            if response.message.tool_calls:
                tools.extend(response.message.tool_calls)

        assistant_msg = {
            "role": "assistant",
            "thinking": thinking,
            "content": content_out,
            "tool_calls": tools,
        }
        self.messages.append(assistant_msg)
        return assistant_msg


if __name__ == "__main__":
    _audio_queue = queue.Queue()
    _speak_queue = queue.Queue()
    _is_speaking = False

    _kg_face = KindaGarten_WebFace(host="0.0.0.0", port=8080)
    kg_audio = KindaGarten_Audio()
    kg_whisper = KindaGarten_Whipser()
    kg_ollama = KindaGarten_Ollama()
    kg_speaker = KindaGarten_Speaker()

    threading.Thread(target=_kg_face.run, daemon=True).start()
    threading.Thread(target=kg_audio.run, daemon=True).start()
    threading.Thread(target=kg_speaker.run, daemon=True).start()

    while True:
        time.sleep(0.02)

        audio_data = _audio_queue.get()

        user_text = kg_whisper.transcribe(audio_data, "en")
        if len(user_text) <= 1:
            print("[SKIP]")
            set_face_state("idle", text="")
            continue
        print("WHISPER:", user_text)

        set_face_state("thinking", text=user_text)
        message = kg_ollama.send_message(user_text)
        bot_reply = message["content"] or ""
        print("BOT:", bot_reply)

        if bot_reply.strip():
            kg_speaker.speak(bot_reply, output_path="output.wav")
        else:
            set_face_state("idle", text="")
