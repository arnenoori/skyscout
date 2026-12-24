"""Small stand-ins for ROS 2, so the real node files run without a ROS install.

Messages refuse the wrong type like the generated rosidl classes do: a float
field takes a float and nothing else. Messages wait in a queue and timers follow
a fake clock, so a five-minute mission takes well under a second to test.
"""

import importlib
import sys
import types
from collections import deque
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / "ros_ws" / "src"


def _message(name, **fields):
    """Build a message class. `fields` maps each field to its default value."""

    def __init__(self, **values):
        for field, default in fields.items():
            object.__setattr__(self, field, default)
        for field, value in values.items():
            setattr(self, field, value)

    def __setattr__(self, field, value):
        assert field in fields, f"{name} has no field '{field}'"
        expected = type(fields[field])
        assert isinstance(value, expected), (
            f"The '{field}' field must be of type '{expected.__name__}', "
            f"got {type(value).__name__}"
        )
        object.__setattr__(self, field, value)

    return type(name, (), {"__init__": __init__, "__setattr__": __setattr__})


String = _message("String", data="")
Bool = _message("Bool", data=False)
Float32 = _message("Float32", data=0.0)
Float64 = _message("Float64", data=0.0)
Point = _message("Point", x=0.0, y=0.0, z=0.0)
Detection2DArray = _message("Detection2DArray", detections=[])


class SetBool:
    Request = _message("SetBool_Request", data=False)
    Response = _message("SetBool_Response", success=False, message="")


class Graph:
    """Every node, topic, timer and service in one test."""

    def __init__(self):
        self.now = 0.0
        self.subscribers = {}
        self.queue = deque()
        self.sent = []
        self.timers = []
        self.services = {}

    def publish(self, topic, message):
        topic = topic.strip("/")
        self.sent.append((topic, message))
        self.queue.append((topic, message))

    def deliver(self):
        """Hand out queued messages. An error in a callback kills a real node."""
        while self.queue:
            topic, message = self.queue.popleft()
            for callback in self.subscribers.get(topic, []):
                callback(message)

    def run(self, seconds, step=0.05):
        """Let time pass: fire timers that are due, then deliver messages."""
        for _ in range(round(seconds / step)):
            self.now += step
            for timer in list(self.timers):
                if not timer.cancelled and self.now + 1e-9 >= timer.due:
                    timer.due += timer.period
                    timer.callback()
                    self.deliver()

    def data(self, topic):
        """The `data` of everything sent on a topic, oldest first."""
        return [message.data for name, message in self.sent if name == topic]

    def messages(self, topic):
        return [message for name, message in self.sent if name == topic]


GRAPH = Graph()


class _Timer:
    def __init__(self, period, callback):
        self.period = period
        self.due = GRAPH.now + period
        self.callback = callback
        self.cancelled = False

    def cancel(self):
        self.cancelled = True


class _Publisher:
    def __init__(self, message_type, topic):
        self.message_type = message_type
        self.topic = topic

    def publish(self, message):
        assert isinstance(message, self.message_type), f"wrong type on {self.topic}"
        GRAPH.publish(self.topic, message)


class _Parameter:
    def __init__(self, value):
        self.value = value

    def get_parameter_value(self):
        return types.SimpleNamespace(string_value=self.value)


class _Logger:
    def debug(self, message):
        pass

    info = warn = warning = error = debug


class Node:
    parameters = {}

    def __init__(self, name):
        self._parameters = {}

    @property
    def context(self):
        """Taken by rclpy and read-only there, so a node cannot use the name."""

    def create_publisher(self, message_type, topic, qos):
        return _Publisher(message_type, topic)

    def create_subscription(self, message_type, topic, callback, qos):
        GRAPH.subscribers.setdefault(topic.strip("/"), []).append(callback)

    def create_timer(self, period, callback):
        timer = _Timer(period, callback)
        GRAPH.timers.append(timer)
        return timer

    def create_service(self, service_type, name, callback):
        GRAPH.services[name] = callback

    def declare_parameter(self, name, value):
        self._parameters[name] = self.parameters.get(name, value)

    def get_parameter(self, name):
        return _Parameter(self._parameters[name])

    def get_logger(self):
        return _Logger()


def _module(name, **members):
    module = types.ModuleType(name)
    module.__dict__.update(members)
    sys.modules[name] = module
    return module


class FakeOpenAI:
    """Answers every request with `reply`, or raises it if it is an exception."""

    reply = "{}"
    keys = []
    models = []

    def __init__(self, api_key):
        FakeOpenAI.keys.append(api_key)
        self.chat = types.SimpleNamespace(
            completions=types.SimpleNamespace(create=self._create)
        )

    def _create(self, **request):
        FakeOpenAI.models.append(request["model"])
        if isinstance(FakeOpenAI.reply, Exception):
            raise FakeOpenAI.reply
        message = types.SimpleNamespace(content=FakeOpenAI.reply)
        return types.SimpleNamespace(choices=[types.SimpleNamespace(message=message)])


class FakeGeminiModel:
    reply = "{}"

    def __init__(self, model):
        pass

    def generate_content(self, prompt, generation_config):
        return types.SimpleNamespace(text=FakeGeminiModel.reply)


def install():
    """Put the stand-ins where the nodes import them from."""
    _module("rclpy")
    _module("rclpy.node", Node=Node)
    _module("std_msgs")
    _module("std_msgs.msg", String=String, Bool=Bool, Float32=Float32, Float64=Float64)
    _module("std_srvs")
    _module("std_srvs.srv", SetBool=SetBool)
    _module("geometry_msgs")
    _module("geometry_msgs.msg", Point=Point)
    _module("vision_msgs")
    _module("vision_msgs.msg", Detection2DArray=Detection2DArray)
    _module("openai", OpenAI=FakeOpenAI)
    genai = _module(
        "google.generativeai",
        configure=lambda api_key: None,
        GenerativeModel=FakeGeminiModel,
        types=types.SimpleNamespace(GenerationConfig=dict),
    )
    _module("google", generativeai=genai)
    for package in SRC.iterdir():
        if str(package) not in sys.path:
            sys.path.insert(0, str(package))


def new_graph():
    """Start a test with an empty graph and the fake clock at zero."""
    GRAPH.__init__()
    FakeOpenAI.keys = []
    FakeOpenAI.models = []
    FakeOpenAI.reply = "{}"
    mock_drone = importlib.import_module("navigation_bridge.mock_drone")
    mock_drone.time = types.SimpleNamespace(time=lambda: GRAPH.now)
    return GRAPH


install()
