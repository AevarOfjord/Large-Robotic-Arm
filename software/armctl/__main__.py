import argparse
import sys
import webbrowser
from pathlib import Path

from . import config
from .arm import ArmError, connect


def main():
    p = argparse.ArgumentParser(prog="armctl", description="Control the robotic arm.")
    p.add_argument("--robot", help="use this robot.toml instead of the built-in one")
    sub = p.add_subparsers(dest="cmd", required=True)
    run = sub.add_parser("run", help="open the control app")
    run.add_argument("--connect", default="auto", metavar="WHERE",
                     help='"auto" for USB, "sim" for a simulated arm, a serial device, or the board\'s '
                          'Wi-Fi address such as fluidnc.local')
    run.add_argument("--port", type=int, default=8420)
    run.add_argument("--no-browser", action="store_true")
    fw = sub.add_parser("firmware", help="write the board's config.yaml from robot.toml")
    fw.add_argument("--board", choices=config.BOARDS, help="instead of the board named in robot.toml")
    fw.add_argument("-o", "--output", default="config.yaml")
    a = p.parse_args()
    try:
        robot = config.load(a.robot)
        if a.cmd == "firmware":
            from .firmware import config_yaml, vref_table
            board = a.board or robot.board["type"]
            Path(a.output).write_text(config_yaml(robot, board))
            print(f"Wrote {a.output} for {board}. Upload it to the board as config.yaml and restart the board.")
            if board == "esp32":
                print("Set the screw on each driver module to:")
                for name, amps, volts in vref_table(robot):
                    print(f"  {name:<11} {volts:.2f} V  ({amps} A)")
            return
        from .server import App, make_server
        app = App(lambda: connect(a.connect, robot))
        server = make_server(app, a.port)
    except (ArmError, config.ConfigError, OSError) as e:
        sys.exit(str(e))
    url = f"http://localhost:{a.port}"
    print(f"The control app is at {url}. Press Ctrl+C to quit; the arm holds its position.")
    if not a.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        try:
            app.arm.stop()
        except ArmError as e:
            sys.exit(str(e))


if __name__ == "__main__":
    main()
