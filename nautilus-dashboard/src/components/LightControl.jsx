import React, { useEffect, useRef } from 'react';
import * as ROSLIB from 'roslib';
import { useRos } from '../hooks/RosContext';  // adapte le chemin

const INTENSITY_STEP = 1.0;
const PUBLISH_HZ     = 50;

const LightControl = () => {
  const ros = useRos();  // ← connexion partagée
  const publisherRef = useRef(null);
  const keysPressed  = useRef({ up: false, down: false });
  const intensityRef = useRef(0.0);

  useEffect(() => {
    if (!ros) return;  // ← attend que la connexion soit prête
    const topic = new ROSLIB.Topic({
      ros,
      name: '/rov/light',
      messageType: 'std_msgs/msg/Float32',
    });
    topic.advertise();
    publisherRef.current = topic;
    // Pas de ros.close() — géré par le provider
  }, [ros]);

  // Boucle de publication permanente
  useEffect(() => {
    const interval = setInterval(() => {
      const { up, down } = keysPressed.current;

      if (up && !down) {
        intensityRef.current = Math.min(1.0, intensityRef.current + INTENSITY_STEP * (PUBLISH_HZ / 1000));
      } else if (down && !up) {
        intensityRef.current = Math.max(0.0, intensityRef.current - INTENSITY_STEP * (PUBLISH_HZ / 1000));
      }

      publisherRef.current?.publish({ data: intensityRef.current });
    }, PUBLISH_HZ);

    return () => clearInterval(interval);
  }, []);

  // Gestion des touches
  useEffect(() => {
    const handleKeyDown = (e) => {
      if (e.repeat) return;
      if (e.key.toLowerCase() === 'f') keysPressed.current.up   = true;
      if (e.key.toLowerCase() === 'v') keysPressed.current.down = true;
    };

    const handleKeyUp = (e) => {
      if (e.key.toLowerCase() === 'f') keysPressed.current.up   = false;
      if (e.key.toLowerCase() === 'v') keysPressed.current.down = false;
    };

    window.addEventListener('keydown', handleKeyDown);
    window.addEventListener('keyup',   handleKeyUp);
    return () => {
      window.removeEventListener('keydown', handleKeyDown);
      window.removeEventListener('keyup',   handleKeyUp);
    };
  }, []);

  return (
    <div className="absolute right-6 bottom-36 z-40 bg-black/70 p-4 rounded border border-white/10 text-center">
      <h3 className="text-[10px] text-slate-400 uppercase">Lampe</h3>
      <div className="text-[9px] text-white/50 mt-1">F: + | V: −</div>
    </div>
  );
};

export default LightControl;