#!/usr/bin/env python3
"""Build a local, self-contained video gallery and silent behavior reel."""
import argparse
import html
import json
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[3]


def caption_video(source, output, summary):
    """Use separate caption lines to avoid FFmpeg rendering newline control glyphs."""
    lines = ["CPU SIMULATION | "+summary["behavior"].replace("_", " ").upper(),
             summary["policy_file"], summary["result"],
             "Beak joint absent: no grasp validation" if summary["behavior"] == "pick"
             else "Ideal sensors | simplified transitions | no hardware validation"]
    with tempfile.TemporaryDirectory() as tmp:
        filters = ["drawbox=x=0:y=0:w=iw:h=108:color=0x101820:t=fill"]
        for i, line in enumerate(lines):
            text = Path(tmp)/f"line-{i}.txt"
            text.write_text(line)
            filters.append("drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf:"
                           f"textfile={text}:fontsize=18:fontcolor=white:x=14:y={10+23*i}")
        subprocess.run(["ffmpeg", "-nostdin", "-loglevel", "error", "-n", "-i", str(source),
                        "-vf", ",".join(filters), "-an", "-c:v", "libx264", "-crf", "21",
                        "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(output)], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    directory = args.directory.resolve()
    summaries = json.loads((directory/"index.json").read_text())
    cards = []
    reel_files = []
    for summary in summaries:
        movie = directory/summary["video"]
        if not movie.is_file():
            raise FileNotFoundError(movie)
        name = summary["behavior"]
        clean = directory/(name+"-demo.mp4")
        caption_video(movie, clean, summary)
        movie = clean
        reel_files.append(movie.name)
        policy = summary["policy_file"]
        policy_link = os.path.relpath(ROOT/"reference/xgoduck/xgoduck_runtime/python"/policy, directory)
        poster = directory/(name+".png")
        moment = "0.1" if name == "getup" else "1.2" if name.startswith("kick_") else "2.0"
        subprocess.run(["ffmpeg", "-nostdin", "-loglevel", "error", "-n", "-ss", moment,
                        "-i", str(movie), "-frames:v", "1", str(poster)], check=True)
        completed = summary["task_completed"]
        status = "pass" if completed else "partial" if completed is None else "fail"
        cards.append(f'''<article><h2>{html.escape(name.replace('_', ' ').title())}</h2>
<p class="{status}">{html.escape(summary['result'])}</p>
<video controls preload="metadata" poster="{poster.name}"><source src="{movie.name}" type="video/mp4"></video>
<p><a href="{html.escape(policy_link, quote=True)}">{html.escape(policy)}</a>
 &middot; <a href="{name}.json">Recorded states and checks</a></p></article>''')
    concat = directory/"reel-files.txt"
    concat.write_text("".join(f"file '{name}'\n" for name in reel_files))
    reel = directory/"all-behaviors.mp4"
    subprocess.run(["ffmpeg", "-nostdin", "-loglevel", "error", "-n", "-f", "concat", "-safe", "0",
                    "-i", str(concat), "-c", "copy", "-an", "-movflags", "+faststart", str(reel)], check=True)
    page = '''<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>XGO Duck behavior demos</title><style>
:root{color-scheme:dark}body{margin:0;background:#111820;color:#e6edf3;font:16px/1.5 system-ui,sans-serif}
main{max-width:1200px;margin:auto;padding:32px}h1{font-size:34px;margin-bottom:8px}h2{margin:0;font-size:22px}
a{color:#83caff}header{max-width:850px;margin-bottom:28px}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(330px,1fr));gap:20px}
article{background:#1b2631;border:1px solid #344251;border-radius:12px;padding:18px}video{width:100%;border-radius:6px}
article p{font-size:14px}.pass{color:#91dfb0}.partial{color:#ffcf7b}.fail{color:#ffa8a8}footer{padding-top:28px;color:#adbac7}
</style><main><header><h1>XGO Duck behavior demos</h1>
<p>Actual CPU MuJoCo rollouts using the pinned vendor ONNX policies and XGO robot models.
These are simulation demonstrations with ideal sensors and simplified behavior transitions.</p>
<p><a href="all-behaviors.mp4">Play the complete silent demo reel</a> &middot; <a href="index.json">Policy inventory and results</a></p>
<p>The pickup clip shows body motion only: this MJCF has no independent beak joint.
Beak opening/closing is a direct servo command, not a separate ONNX policy.</p></header><section class="grid">'''
    page += "\n".join(cards)
    page += '''</section><footer>Not physical-robot validation. Roller behavior uses roller-equipped feet.
Policy files remain in your local reference directory; their upstream terms apply.</footer></main></html>'''
    (directory/"gallery.html").write_text(page)
    print(directory/"gallery.html")
    print(reel)


if __name__ == "__main__":
    main()
