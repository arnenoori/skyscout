import ROSLIB from 'roslib';
import type { DroneLink, LinkEvents } from './types.ts';

const ROSBRIDGE_URL = 'ws://localhost:9090';
const SERVICE_TIMEOUT_MS = 5000;

export function openRosbridge({ onOpen, onClose }: LinkEvents) {
  let ros: ROSLIB.Ros;
  try {
    ros = new ROSLIB.Ros({ url: ROSBRIDGE_URL });
  } catch {
    // Some browsers refuse a plain websocket from a secure page.
    onClose();
    return;
  }

  const link: DroneLink = {
    publish(topic, data) {
      new ROSLIB.Topic({
        ros,
        name: topic,
        messageType: 'std_msgs/String',
      }).publish(new ROSLIB.Message({ data }));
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
      return new Promise((resolve) => {
        const fail = (message: string) => resolve({ success: false, message });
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

  ros.on('connection', () => onOpen(link));
  // roslib treats an unhandled 'error' as fatal. 'close' always follows it.
  ros.on('error', () => {});
  ros.on('close', onClose);
}
