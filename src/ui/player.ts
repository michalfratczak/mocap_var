/** Playback state: current frame, play/pause, speed and looping. */

type Listener = () => void;

export class Player {
  frame = 0;
  playing = false;
  speed = 1;
  loop = true;
  frameCount = 1;
  frameTime = 1 / 120;

  private listeners = new Set<Listener>();
  private raf = 0;
  private last = 0;
  private acc = 0;

  subscribe(fn: Listener): () => void {
    this.listeners.add(fn);
    return () => this.listeners.delete(fn);
  }

  private emit() {
    for (const fn of this.listeners) fn();
  }

  setClip(frameCount: number, frameTime: number) {
    this.pause();
    this.frameCount = Math.max(1, frameCount);
    this.frameTime = frameTime;
    this.frame = 0;
    this.emit();
  }

  seek(frame: number) {
    const f = Math.max(0, Math.min(this.frameCount - 1, Math.round(frame)));
    if (f !== this.frame) {
      this.frame = f;
      this.emit();
    }
  }

  step(n: number) {
    this.pause();
    this.seek(this.frame + n);
  }

  setSpeed(speed: number) {
    this.speed = speed;
    this.emit();
  }

  setLoop(loop: boolean) {
    this.loop = loop;
    this.emit();
  }

  play() {
    if (this.playing) return;
    if (this.frame >= this.frameCount - 1) this.frame = 0;
    this.playing = true;
    this.acc = 0;
    this.last = performance.now();
    this.raf = requestAnimationFrame(this.tick);
    this.emit();
  }

  pause() {
    if (!this.playing) return;
    this.playing = false;
    cancelAnimationFrame(this.raf);
    this.emit();
  }

  toggle() {
    if (this.playing) this.pause();
    else this.play();
  }

  private tick = (now: number) => {
    if (!this.playing) return;
    this.acc += (Math.min(now - this.last, 100) / 1000) * this.speed;
    this.last = now;
    const advance = Math.floor(this.acc / this.frameTime);
    if (advance > 0) {
      this.acc -= advance * this.frameTime;
      let f = this.frame + advance;
      if (f >= this.frameCount) {
        if (this.loop) f %= this.frameCount;
        else {
          this.frame = this.frameCount - 1;
          this.pause();
          return;
        }
      }
      this.frame = f;
      this.emit();
    }
    this.raf = requestAnimationFrame(this.tick);
  };
}
