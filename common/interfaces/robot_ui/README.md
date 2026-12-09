# robot_ui

A touch-screen web interface for the robot's tablet (or any browser), connected to ROS 2
through [rosbridge](https://github.com/RobotWebTools/rosbridge_suite). A task tells the UI
which screen to show by publishing on `/tablet/screen`, and the UI publishes the user's
input back on ROS topics.

It is useful when speech input is unavailable or unreliable, and for starting tasks or
confirming commands without a dedicated operator. It is included by the `GPSR` launch
files.

The UI itself is a [Next.js](https://nextjs.org/) app in `robot-interface/`.

## Quick start

```bash
ros2 launch robot_ui robot_ui.launch.py ros_ip:=<robot or laptop IP>
```

Then open `http://<ros_ip>:3000` in the tablet's browser. The first start runs `npm install`
and `next build`, which takes a while; Node.js 18 is installed in the LASR container by
`ros2.def`.

### Launch arguments (`robot_ui.launch.py`)

| Argument | Default | Description |
|---|---|---|
| `ros_ip` | `10.68.0.139` | Address rosbridge binds to; also passed to the UI as `ROS_IP` so the browser knows where to connect. |
| `port` | `9090` | rosbridge WebSocket port. The UI always connects to port 9090, so only change this together with `components/App.tsx`. |

The launch file starts `rosbridge_websocket` and, after 2 s, builds and serves the UI with
`next start` (port 3000).

### Executables

| Command | Description |
|---|---|
| `ros2 run robot_ui build` | `npm install` and `next build` in the installed UI directory. |
| `ros2 run robot_ui start` | Serve a built UI on port 3002 (run `build` first). |
| `ros2 run robot_ui dev` | Run the Next.js development server (hot reload). |

These do not start rosbridge; run `ros2 launch rosbridge_server rosbridge_websocket_launch.xml`
separately if you use them.

## ROS interface

### Screens

Publish a `std_msgs/String` on `/tablet/screen` to change what the tablet shows:

| `data` | Screen | When the user presses... | Published |
|---|---|---|---|
| `home` (or anything not listed) | TIAGo picture / "Connecting..." | — | — |
| `ready` | Big "ready" button | the button | `std_msgs/Empty` on `/tablet/ready` |
| `yes_no` | Yes / No buttons | Yes or No | `robot_ui/Confirm` on `/tablet/confirm` (`value` true/false) |
| `order` | Product menu (drinks, fruits, snacks, ...) | Finish | `robot_ui/Order` on `/tablet/order` (`products`: list of product ids) |
| `done` | "Done" button | the button | `std_msgs/Empty` on `/tablet/done` |
| `debug` | ROS connection status | — | — |

After a button is pressed the UI goes back to `home`.

```bash
ros2 topic pub --once /tablet/screen std_msgs/msg/String "{data: 'yes_no'}"
ros2 topic echo /tablet/confirm
```

### Messages

| Message | Fields |
|---|---|
| `robot_ui/msg/Order` | `string[] products` |
| `robot_ui/msg/Confirm` | `bool value` |

## Development

```bash
cd robot-interface
npm install
ROS_IP=127.0.0.1 npm run dev     # http://localhost:3000
```

Screens are in `components/screens/`; the topic wiring is in `components/App.tsx`, and the
product list for the order screen is in `components/screens/CreateOrder.tsx`.
