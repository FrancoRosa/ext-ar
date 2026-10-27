// Draws the camera video on a 2D canvas behind the transparent WebGL canvas.
// Decodes one JPEG at a time and always jumps to the newest frame, so latency never builds up.

export class VideoBackground {
  constructor(canvas, onFrame) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.onFrame = onFrame;
    this.pending = null;
    this.decoding = false;
  }

  push(header, jpeg) {
    this.pending = { header, jpeg };
    this.drain();
  }

  async drain() {
    if (this.decoding) return;
    this.decoding = true;
    while (this.pending) {
      const { header, jpeg } = this.pending;
      this.pending = null;
      const bitmap = await createImageBitmap(jpeg);
      if (this.canvas.width !== bitmap.width || this.canvas.height !== bitmap.height) {
        this.canvas.width = bitmap.width;
        this.canvas.height = bitmap.height;
      }
      this.ctx.drawImage(bitmap, 0, 0);
      bitmap.close();
      this.onFrame(header);
    }
    this.decoding = false;
  }
}
