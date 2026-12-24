import type { DroneLink, LinkEvents } from './types.ts';

const ROSBRIDGE_URL = 'ws://localhost:9090';
const SERVICE_TIMEOUT_MS = 5000;

/** Most visitors have no ROS server, so look for one before loading roslib. */
export function openRosbridge(events: LinkEvents) {
  let probe: WebSocket;
  try {
    probe = new WebSocket(ROSBRIDGE_URL);
  } catch {
    // Some browsers refuse a plain websocket from a secure page.
    events.onClose();
    return;
  }
  probe.onerror = () => events.onClose();
  probe.onopen = () => {
    probe.close();
    import('roslib').then(
      ({ default: ROSLIB }) => openLink(ROSLIB, events),
      events.onClose
    );
  };
}

function openLink(
  ROSLIB: typeof import('roslib'),
  { onOpen, onClose }: LinkEvents
) {
  const ros = new ROSLIB.Ros({ url: ROSBRIDGE_URL });

  const commands = new ROSLIB.Topic({
    ros,
    name: '/web_command',
    messageType: 'std_msgs/String',
  });

  const link: DroneLink = {
    publish(topic, data) {
      const target =
        topic === commands.name
          ? commands
          : new ROSLIB.Topic({
              ros,
              name: topic,
              messageType: 'std_msgs/String',
            });
      target.publish(new ROSLIB.Message({ data }));
    },
    subscribe(name, messageType, onMessage) {
      new ROSLIB.Topic({ ros, name, messageType }).subscribe(onMessage);
    },
    setMock(mock) {
      const service = new ROSLIB.Service({
        ros,
        name: '/set_connection_mode',
        serviceType: 'std_srvs/SetBool',
      });
      return new Promise((resolve, reject) => {
        const fail = (message: string) => reject(new Error(message));
        const timer = setTimeout(
          () => fail('The drone did not answer the switch.'),
          SERVICE_TIMEOUT_MS
        );
        service.callService(
          new ROSLIB.ServiceRequest({ data: mock }),
          (result) => {
            clearTimeout(timer);
            resolve(result as { success: boolean; message: string });
          },
          (error) => {
            clearTimeout(timer);
            fail(`The drone could not switch: ${error}`);
          }
        );
      });
    },
    close: () => ros.close(),
  };

  ros.on('connection', () => {
    // ROS drops a message sent before it has matched us to a listener. Announce
    // the topic now, so that even a stop sent right away has the best chance.
    commands.advertise();
    onOpen(link);
  });
  // roslib treats an unhandled 'error' as fatal. 'close' always follows it.
  ros.on('error', () => {});
  ros.on('close', onClose);
}
