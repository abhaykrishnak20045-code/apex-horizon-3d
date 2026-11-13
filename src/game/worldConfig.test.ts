import test from 'node:test';
import assert from 'node:assert/strict';
import {
  CAR_CONFIG,
  ROAD_CONFIG,
  TERRAIN_CONFIG,
  generateMountainPeaks,
  generateRockPlacements,
  generateTreePlacements,
  groundHeightAt,
  isOnRoad,
} from './worldConfig';

test('road top surface is flat at y = 0 and grass corridor sits cleanly below it', () => {
  assert.equal(ROAD_CONFIG.surfaceY, 0);
  assert.ok(groundHeightAt(0, 0) < ROAD_CONFIG.surfaceY);
  assert.ok(groundHeightAt(ROAD_CONFIG.halfWidth + 0.5, 50) <= -0.02);
  assert.equal(isOnRoad(0), true);
  assert.equal(isOnRoad(ROAD_CONFIG.halfWidth), true);
  assert.equal(isOnRoad(ROAD_CONFIG.halfWidth + ROAD_CONFIG.shoulderWidth + 1), false);
});

test('car wheel bottom aligns exactly with road surface at restingBodyY', () => {
  const tireBottomWorldY =
    CAR_CONFIG.restingBodyY + CAR_CONFIG.wheelYOffset - CAR_CONFIG.wheelRadius;
  assert.ok(
    Math.abs(tireBottomWorldY - ROAD_CONFIG.surfaceY) < 1e-9,
    `Expected tire bottom at 0, got ${tireBottomWorldY}`,
  );
  assert.ok(CAR_CONFIG.spawnY > CAR_CONFIG.restingBodyY);
  assert.ok(CAR_CONFIG.dropTestY > CAR_CONFIG.spawnY);
});

test('trees, rocks, and mountain peaks never intrude onto the asphalt road', () => {
  const trees = generateTreePlacements();
  const rocks = generateRockPlacements();
  const mountains = generateMountainPeaks();

  assert.ok(trees.length >= 100);
  assert.ok(rocks.length >= 50);
  assert.ok(mountains.length >= 20);

  for (const tree of trees) {
    assert.ok(
      Math.abs(tree.x) >= TERRAIN_CONFIG.treeClearanceHalfWidth,
      `Tree at x=${tree.x} is too close to road`,
    );
    assert.equal(tree.y, groundHeightAt(tree.x, tree.z));
  }

  for (const rock of rocks) {
    assert.ok(
      Math.abs(rock.x) >= TERRAIN_CONFIG.rockClearanceHalfWidth,
      `Rock at x=${rock.x} is too close to road`,
    );
    assert.equal(rock.y, groundHeightAt(rock.x, rock.z));
  }

  for (const peak of mountains) {
    // Mountains either flank far outside the road corridor or sit far down the road horizon
    const clearsSide = Math.abs(peak.x) > 35;
    const clearsEnd = Math.abs(peak.z) > 320;
    assert.ok(clearsSide || clearsEnd, `Mountain at (${peak.x}, ${peak.z}) blocks road`);
  }
});
