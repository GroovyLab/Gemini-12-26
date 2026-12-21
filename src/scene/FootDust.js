import * as THREE from 'three';

/**
 * Lightweight pooled matte grey dust puffs for grounding high-energy motion:
 * sprint footfalls, hard stops, 180° plant-and-cuts, jump takeoffs, and landings.
 * Zero textures — pure soft low-poly studio puffs that match the greybox aesthetic.
 */
export class FootDust {
  constructor(scene, maxParticles = 48) {
    this.pool = [];
    this.cursor = 0;

    const geo = new THREE.SphereGeometry(0.11, 7, 6);
    for (let i = 0; i < maxParticles; i++) {
      const mat = new THREE.MeshBasicMaterial({
        color: 0xd0d4db,
        transparent: true,
        opacity: 0,
        depthWrite: false,
      });
      const mesh = new THREE.Mesh(geo, mat);
      mesh.visible = false;
      scene.add(mesh);

      this.pool.push({
        mesh,
        mat,
        vx: 0,
        vy: 0,
        vz: 0,
        age: 0,
        life: 0.45,
        startScale: 0.4,
        endScale: 1.5,
        startOpacity: 0.35,
        active: false,
      });
    }
  }

  emit(x, y, z, count = 3, intensity = 1.0, dirX = 0, dirZ = 0) {
    for (let i = 0; i < count; i++) {
      const p = this.pool[this.cursor];
      this.cursor = (this.cursor + 1) % this.pool.length;

      const ang = Math.random() * Math.PI * 2;
      const spread = (0.35 + Math.random() * 0.85) * intensity;

      p.mesh.position.set(
        x + (Math.random() - 0.5) * 0.16,
        y + 0.03 + Math.random() * 0.04,
        z + (Math.random() - 0.5) * 0.16
      );
      p.vx = Math.cos(ang) * spread * 0.65 + dirX * (0.6 + Math.random() * 0.5);
      p.vy = (0.35 + Math.random() * 0.55) * intensity;
      p.vz = Math.sin(ang) * spread * 0.65 + dirZ * (0.6 + Math.random() * 0.5);
      p.age = 0;
      p.life = 0.28 + Math.random() * 0.28;
      p.startScale = 0.32 + Math.random() * 0.22;
      p.endScale = (1.1 + Math.random() * 0.9) * Math.min(1.4, 0.7 + intensity * 0.4);
      p.startOpacity = Math.min(0.42, 0.20 + intensity * 0.14);
      p.active = true;
      p.mesh.visible = true;
      p.mesh.scale.setScalar(p.startScale);
      p.mat.opacity = p.startOpacity;
    }
  }

  clear() {
    for (let i = 0; i < this.pool.length; i++) {
      this.pool[i].active = false;
      this.pool[i].mesh.visible = false;
    }
  }

  update(dt) {
    const drag = Math.exp(-3.6 * dt);
    for (let i = 0; i < this.pool.length; i++) {
      const p = this.pool[i];
      if (!p.active) continue;

      p.age += dt;
      if (p.age >= p.life) {
        p.active = false;
        p.mesh.visible = false;
        continue;
      }

      const t = p.age / p.life;
      p.mesh.position.x += p.vx * dt;
      p.mesh.position.y += p.vy * dt;
      p.mesh.position.z += p.vz * dt;
      p.vx *= drag;
      p.vz *= drag;
      p.vy *= Math.exp(-2.8 * dt);

      const easeOut = 1 - Math.pow(1 - t, 2);
      const scale = p.startScale + (p.endScale - p.startScale) * easeOut;
      p.mesh.scale.set(scale, scale * 0.72, scale);
      p.mat.opacity = p.startOpacity * (1 - t) * (1 - t);
    }
  }
}
