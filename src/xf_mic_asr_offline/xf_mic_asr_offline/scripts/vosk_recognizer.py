#!/usr/bin/env python3
import atexit
import json
import subprocess

import rospy
from std_msgs.msg import String, Int8
from vosk import Model, KaldiRecognizer

COMMANDS = {
    "小车前进": "小车前进",
    "小车后退": "小车后退",
    "小车左转": "小车左转",
    "小车右转": "小车右转",
    "小车停":   "小车停",
    "小车停止": "小车停",
    "小车休眠": "小车休眠",
    "小车过来": "小车过来",
    "小车去i点": "小车去I点",
    "小车去j点": "小车去J点",
    "小车去k点": "小车去K点",
    "小车雷达跟随": "小车雷达跟随",
    "关闭雷达跟随": "关闭雷达跟随",
    "小车色块跟随": "小车色块跟随",
    "关闭色块跟随": "关闭色块跟随",
    "打开自主建图": "打开自主建图",
    "关闭自主建图": "关闭自主建图",
    "开始导航": "开始导航",
    "关闭导航": "关闭导航"
}

class VoskArecordNode:
    def __init__(self):
        rospy.init_node("vosk_recognizer")

        self.pub_voice = rospy.Publisher("voice_words", String, queue_size=3)
        self.pub_awake = rospy.Publisher("awake_flag", Int8, queue_size=3)

        self.device = rospy.get_param("~arecord_device", "hw:1,0")
        self.sample_rate = int(rospy.get_param("~sample_rate", 16000))
        self.chunk_size = int(rospy.get_param("~chunk_size", 4000))
        model_path = rospy.get_param("~model_path")

        rospy.loginfo("Loading Vosk model from %s ...", model_path)
        self.model = Model(model_path)
        self.rec = KaldiRecognizer(self.model, self.sample_rate)
        self.rec.SetWords(False)

        cmd = [
            "arecord", "-q",
            "-D", self.device,
            "-r", str(self.sample_rate),
            "-f", "S16_LE",
            "-c", "1"
        ]
        rospy.loginfo("Starting arecord: %s", " ".join(cmd))
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        atexit.register(self.cleanup)

    def cleanup(self):
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()

    def listen(self):
        while not rospy.is_shutdown():
            data = self.proc.stdout.read(self.chunk_size)
            if not data:
                continue

            if self.rec.AcceptWaveform(data):
                result = json.loads(self.rec.Result())
                text = result.get("text", "").replace(" ", "")
                if not text:
                    continue
                rospy.loginfo("识别到文本: %s", text)
                for key, output in COMMANDS.items():
                    if key in text:
                        msg = String(data=output)
                        self.pub_voice.publish(msg)
                        if output == "小车休眠":
                            self.pub_awake.publish(Int8(data=0))
                        else:
                            self.pub_awake.publish(Int8(data=1))
                        rospy.loginfo("匹配指令: %s", output)
                        break
            # 可选：处理 partial 结果
            # else:
            #     partial = json.loads(self.rec.PartialResult()).get("partial", "")
            #     rospy.logdebug("partial: %s", partial)

if __name__ == "__main__":
    node = VoskArecordNode()
    try:
        node.listen()
    finally:
        node.cleanup()
