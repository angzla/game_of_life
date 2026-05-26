import gab.opencv.*;
import processing.video.*;
import java.awt.*;
import processing.sound.*;

Flock flock;
AudioIn in;
FFT fft;
PitchDetector pitchDetector;
Amplitude amp;
Waveform waveform;
int bands = 32;
float[] spectrum;
Capture video;
ArrayList<PVector> contourPoints = new ArrayList<PVector>();
ArrayList<PVector> contourPhysics = new ArrayList<PVector>();
OpenCV contourOpenCV;
ArrayList<Contour> contours;


void setup() {
  fullScreen();
  
  // use webcam native resolution
  video = new Capture(this, 640, 480);
  
  contourOpenCV = new OpenCV(this, 640, 480);
  colorMode(HSB, 255);

  video.start();
  
  flock = new Flock();

  // Initialize Sound library components
  in = new AudioIn(this, 0);
  in.start();

  fft = new FFT(this, bands);
  fft.input(in);
  spectrum = new float[bands];

  amp = new Amplitude(this);
  amp.input(in);
  
  pitchDetector = new PitchDetector(this);
  pitchDetector.input(in);  // Connect input
  
  waveform = new Waveform(this, 100); //100 is the number of samples you want read at a time
  waveform.input(in);

  // Start with some boids
  for (int i = 0; i < 30; i++) {
    flock.addBoid(new Boid(random(width), random(height)));
  }
}

void draw() {

  // Read webcam
  if (video.available()) {
    video.read();
  }
  
  video.loadPixels();

  // flip horizontally into a new PImage
  PImage flipped = createImage(video.width, video.height, RGB);
  video.loadPixels();
  flipped.loadPixels();
  
  for (int y = 0; y < video.height; y++) {
    for (int x = 0; x < video.width; x++) {
      int src = x + y * video.width;
      int dst = (video.width - x - 1) + y * video.width;
      flipped.pixels[dst] = video.pixels[src];
    }
  }
  
  flipped.updatePixels();

  // ===== FULLSCREEN CAMERA BACKGROUND (NO STRETCHING) =====

  float videoAspect = (float) video.width / video.height;
  float screenAspect = (float) width / height;

  if (videoAspect > screenAspect) {
    // Camera is wider than screen
    float newWidth = height * videoAspect;
    image(flipped, (width - newWidth)/2, 0, newWidth, height);
  } else {
    // Camera is taller than screen
    float newHeight = width / videoAspect;
    image(flipped, 0, (height - newHeight)/2, width, newHeight);
  }
 
  float scaleX = (float) width / video.width;
  float scaleY = (float) height / video.height;
  
  
  // ===== CONTOUR DETECTION =====

  contourOpenCV.loadImage(flipped);
  
  contourOpenCV.gray();
  contourOpenCV.blur(5);
  contourOpenCV.threshold(100);
  
  contours = contourOpenCV.findContours();
  
  contourPoints.clear();
  
  for (Contour contour : contours) {
    
      ArrayList<PVector> pts =
      contour.getPolygonApproximation().getPoints();
  
    for (PVector p : pts) {
      contourPhysics.add(new PVector(
        p.x * scaleX,
        p.y * scaleY
      ));
    }
    
    //stroke(0, 255, 180, 120);
    //strokeWeight(6);
    //noFill();
  
    //beginShape();
  
    //for (PVector p : pts) {
  
    //  float sx = p.x * scaleX;
    //  float sy = p.y * scaleY;
  
    //  vertex(sx, sy);
  
    //  contourPoints.add(
    //    new PVector(sx, sy)
    //  );
    //}
  
    //endShape(CLOSE);
  
    ArrayList<PVector> points =
      contour.getPoints();
    
    strokeWeight(5);
    strokeJoin(ROUND);
    strokeCap(ROUND);
    smooth();
    float hue = (frameCount * 0.3 + amp.analyze() * 200) % 255;
    stroke(hue, 100, 100, 200);
    
    beginShape();
    noFill();
    
    for (int i = 0; i < points.size(); i++) {
    
      PVector p = points.get(i);
    
      float sx = p.x * scaleX;
      float sy = p.y * scaleY;
    
      // use curveVertex for smoothing
      curveVertex(sx, sy);
    }
    
    // repeat endpoints for curve stability
    if (points.size() > 2) {
      PVector p0 = points.get(0);
      PVector p1 = points.get(1);
    
      curveVertex(p0.x * scaleX, p0.y * scaleY);
      curveVertex(p1.x * scaleX, p1.y * scaleY);
    }
    
    endShape(CLOSE);


  }
  
  // Analyze audio
  fft.analyze(spectrum);
  float volume = amp.analyze() * 10;
  
  // Get pitch in Hz
  float pitchHZ = pitchDetector.analyze();  // Returns the detected pitch
  println("Pitch HZ:", pitchHZ);
  
  int MAX_BOIDS = 100;

  flock.modifyBehavior(volume, pitchHZ); 

  // Influence boid behavior based on frequency bands
  flock.run(spectrum, pitchHZ);
  
  for (int i = 0; i < spectrum.length; i++) {
  println("Spectrum[" + i + "]: " + spectrum[i]);
}

  if (volume > 0.3) {
    int numToAdd = int(random(volume, volume * 50)); // Randomize count
    for (int i = 0; i < numToAdd; i++) {
      if (flock.boids.size() < MAX_BOIDS) {
        flock.addBoid(new Boid(random(width), random(height)));
      }
    }
  }

  // Control flock behavior
    flock.modifyBehavior(volume, pitchHZ);
    flock.run(spectrum, pitchHZ);
}

// The Flock class
class Flock {
  ArrayList<Boid> boids;

  Flock() {
    boids = new ArrayList<Boid>();
  }

  void run(float[] spectrum, float pitchHZ) {
    for (Boid b : boids) {
      b.run(boids, spectrum, pitchHZ);
    }
  }

  void addBoid(Boid b) {
    boids.add(b);
  }
  
  void modifyBehavior(float volume, float pitchHZ) {
  for (Boid b : flock.boids) {
    float speedFactor = map(volume, 0, 1, 1, 10);
    float directionFactor = map(pitchHZ, 20, 2000, -1, 1);
    
    b.maxspeed = speedFactor;
    b.maxforce = speedFactor * 0.02;
    
    // If pitch changes suddenly, boids will scatter
    if (abs(pitchHZ - b.lastPitch) > 100) {
      b.velocity.rotate(directionFactor * HALF_PI);  // Rotate based on pitch shifts
    }
    
    b.lastPitch = pitchHZ;
  }
}


}

// The Boid class
class Boid {
  PVector position, velocity, acceleration;
  float r, maxforce, maxspeed;
  color particleColor;
  float lastPitch;
  ArrayList<PVector> trail; // Store past positions for the trail
  int trailLength = 20; // Number of positions to store
  
  boolean hitContour = false;
  float rainbowHue = 0;
  int scatterTimer = 0;

  Boid(float x, float y) {
    acceleration = new PVector(0, 0);
    float angle = random(TWO_PI);
    velocity = new PVector(cos(angle), sin(angle));
    position = new PVector(x, y);
    r = 6.0;
    maxspeed = 2;
    maxforce = 0.03;
    
    particleColor = color(255); // Default white
    
    lastPitch = 0;
    trail = new ArrayList<PVector>(); // Initialize trail
  }

  void run(ArrayList<Boid> boids, float[] spectrum, float pitchHZ) {
    flock(boids, spectrum, pitchHZ);
    
    // Get high frequency energy
    update(pitchHZ);
    updateColor(spectrum);
    borders();
    render();
  
    followContours(
    contourPhysics,
    amp.analyze() * 10,
    pitchHZ);
   
  }

  void applyForce(PVector force, float pitchHZ) {
    float pitchFactor = map(pitchHZ, 20, 20000, 0.5, 2); // Scale force
    force.mult(pitchFactor);
    acceleration.add(force);
  }

  void flock(ArrayList<Boid> boids, float[] spectrum, float pitchHZ) {
    PVector sep = separate(boids);
    PVector ali = align(boids);
    PVector coh = cohesion(boids);

    // Influence forces based on frequency spectrum
    float bass = spectrum[0] * 10; // Low frequencies affect separation
    float mid = spectrum[10] * 5;  // Mid frequencies affect alignment
    float high = spectrum[20] * 3; // High frequencies affect cohesion

    sep.mult(1.5 + bass);
    ali.mult(1.0 + mid);
    coh.mult(1.0 + high);

    applyForce(sep, pitchHZ);
    applyForce(ali, pitchHZ);
    applyForce(coh, pitchHZ);
  }

  void update(float pitchHZ) {
    //velocity.add(acceleration);
    PVector desiredVel = PVector.add(velocity, acceleration);
    velocity.lerp(desiredVel, 0.08);
    
    // Ensure pitch is valid before using it
    if (pitchHZ > 0) {
      // Increase speed dynamically with music
        float speedBoost = map(pitchHZ, 20, 20000, 1, 8);
        maxspeed = constrain(speedBoost, 1, 10); // Keep within a reasonable range
        velocity.mult(1 + (maxspeed / 10)); // Scale velocity directly
    }

    velocity.limit(maxspeed);
    position.add(velocity);
    acceleration.mult(0);
    
    if (trail.size() > 0) {

    PVector last = trail.get(trail.size() - 1);
  
    // if boid teleported across screen,
    // break the trail
    if (PVector.dist(position, last) > 100) {
      trail.clear();
    }
  }
    
    trail.add(position.copy());
    if (trail.size() > trailLength) {
        trail.remove(0); // Remove old positions when moving
    }
    
    // contour scatter decay
    if (scatterTimer > 0) {
    
      scatterTimer--;
    
      // random jitter while scattered
      PVector jitter = PVector.random2D();
      jitter.mult(0.8);
    
      acceleration.add(jitter);
    
    } else {
    
      hitContour = false;
    }
    
  }

void updateColor(float[] spectrum) {
    
    int maxIndex = spectrum.length - 1;

    float low = (spectrum[min(0, maxIndex)] + spectrum[min(1, maxIndex)] + spectrum[min(2, maxIndex)]) / 3;
    float mid = (spectrum[min(8, maxIndex)] + spectrum[min(9, maxIndex)] + spectrum[min(10, maxIndex)]) / 3;
    float high = (spectrum[min(18, maxIndex)] + spectrum[min(19, maxIndex)] + spectrum[min(20, maxIndex)]) / 3;
  
    mid *= 17;  // Boost mid frequencies (green)
    high *= 65; // Boost high frequencies (blue)
  
    float maxVal = max(low, max(mid, max(high, 0.0001))); 
  
    float r = map(low / maxVal, 0, 1, 50, 255);
    float g = map(mid / maxVal, 0, 1, 50, 255);
    float b = map(high / maxVal, 0, 1, 50, 255);
  
    particleColor = lerpColor(particleColor, color(r, g, b), 0.1);

    // Add an occasional color reset on volume spikes
    if (amp.analyze() > 0.5) {
        particleColor = color(random(255), random(255), random(255));
    }
}


void render() {
  if (trail.size() < 2) return;

  int cellSize = 40;

  noStroke();

  for (int i = 0; i < trail.size(); i++) {

    PVector p = trail.get(i);

    // fade older cells
    float alpha = 80;

    int s = int(cellSize);

    // snap to grid
    int gx = floor(p.x / cellSize) * cellSize;
    int gy = floor(p.y / cellSize) * cellSize;

    // rainbow contour-hit mode
    if (hitContour) {

      rainbowHue += 0.8;

      if (rainbowHue > 255) {
        rainbowHue = 0;
      }

      fill(rainbowHue, 255, 255, alpha);

    } else {

      fill(
        hue(particleColor),
        saturation(particleColor),
        brightness(particleColor),
        alpha
      );
    }

    rect(gx, gy, s, s);
  }
}


  void borders() {
    if (position.x < -r) position.x = width + r;
    if (position.y < -r) position.y = height + r;
    if (position.x > width + r) position.x = -r;
    if (position.y > height + r) position.y = -r;
  }

  PVector separate(ArrayList<Boid> boids) {
    float desiredSeparation = 25.0;
    PVector steer = new PVector(0, 0);
    int count = 0;
    for (Boid other : boids) {
      float d = PVector.dist(position, other.position);
      if ((d > 0) && (d < desiredSeparation)) {
        PVector diff = PVector.sub(position, other.position);
        diff.normalize();
        diff.div(d);
        steer.add(diff);
        count++;
      }
    }
    if (count > 0) steer.div(count);
    if (steer.mag() > 0) {
      steer.normalize();
      steer.mult(maxspeed);
      steer.sub(velocity);
      steer.limit(maxforce);
    }
    return steer;
  }

  PVector align(ArrayList<Boid> boids) {
    float neighborDist = 50;
    PVector sum = new PVector(0, 0);
    int count = 0;
    for (Boid other : boids) {
      float d = PVector.dist(position, other.position);
      if ((d > 0) && (d < neighborDist)) {
        sum.add(other.velocity);
        count++;
      }
    }
    if (count > 0) {
      sum.div(count);
      sum.normalize();
      sum.mult(maxspeed);
      PVector steer = PVector.sub(sum, velocity);
      steer.limit(maxforce);
      return steer;
    }
    return new PVector(0, 0);
  }

  PVector cohesion(ArrayList<Boid> boids) {
    float neighborDist = 50;
    PVector sum = new PVector(0, 0);
    int count = 0;
    for (Boid other : boids) {
      float d = PVector.dist(position, other.position);
      if ((d > 0) && (d < neighborDist)) {
        sum.add(other.position);
        count++;
      }
    }
    if (count > 0) {
      sum.div(count);
      return seek(sum);
    }
    return new PVector(0, 0);
  }

  PVector seek(PVector target) {
    PVector desired = PVector.sub(target, position);
    desired.normalize();
    desired.mult(maxspeed);
    PVector steer = PVector.sub(desired, velocity);
    steer.limit(maxforce);
    return steer;
  }
  
  
  void followContours(ArrayList<PVector> contourPoints,
                    float volume,
                    float pitchHZ) {

  PVector nearest = null;

  float nearestDist = 999999;

  // find nearest contour point
  for (PVector p : contourPoints) {

    float d = PVector.dist(position, p);

    if (d < nearestDist) {
      nearestDist = d;
      nearest = p;
    }
  }

  if (nearest != null) {

    PVector dir =
      PVector.sub(nearest, position);

    dir.normalize();

    // ===== FLOW ALONG CONTOUR =====

    if (nearestDist < 250) {

      PVector attraction = dir.copy();

      float attractStrength =
        map(nearestDist, 0, 250, 0.2, 0.005);

      attraction.mult(attractStrength);

      // tangent movement
      PVector tangent =
        new PVector(-dir.y, dir.x);

      float flow =
        map(volume, 0, 1, 0.2, 5);

      tangent.mult(flow);

      if (pitchHZ > 300) {
        tangent.mult(-1);
      }

      applyForce(attraction, pitchHZ);
      applyForce(tangent, pitchHZ);
    }

    // ===== CONTOUR COLLISION =====

    if (nearestDist < 20) {

      hitContour = true;

      scatterTimer = 20;

      // explosive push away from contour
      PVector explode =
        PVector.sub(position, nearest);

      explode.normalize();

      explode.mult(random(2, 6));

      velocity.add(explode);

      // extra chaos
      velocity.rotate(random(-PI/2, PI/2));
    }
  }
}
  
  
}
