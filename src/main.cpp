#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <box2d/box2d.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <string>
#include <vector>

#include "core/glfw_context.h"
#include "core/input.h"
#include "core/window.h"
#include "draw.h"

namespace {
constexpr int kWindowWidth = 800;
constexpr int kWindowHeight = 600;

constexpr float kPixelsPerMeter = 32.0f;
constexpr float kGravity = 9.81f;
constexpr float kPi = 3.14159265f;

constexpr float kStepDt = 1.0f / 60.0f;
constexpr float kMaxFrameTime = 0.05f;
constexpr int kVelocityIterations = 8;
constexpr int kPositionIterations = 3;

constexpr float kGroundX = 12.5f;
constexpr float kGroundY = 1.0f;
constexpr float kGroundHalfWidth = 12.5f;
constexpr float kGroundHalfHeight = 0.5f;
constexpr float kGroundTop = kGroundY + kGroundHalfHeight;

constexpr float kPivotX = 3.0f;
constexpr float kPivotY = 2.5f;
constexpr float kBaseHalfWidth = 0.8f;
constexpr float kBaseHalfHeight = 0.5f;

constexpr float kBarrelLength = 1.5f;
constexpr float kBarrelHalfThickness = 0.25f;
constexpr float kMinAngle = 5.0f * kPi / 180.0f;
constexpr float kMaxAngle = 85.0f * kPi / 180.0f;
constexpr float kMuzzleSize = 8.0f;

constexpr float kMinPower = 20.0f;
constexpr float kMaxPower = 120.0f;
constexpr float kChargeRate = 50.0f;
constexpr float kBarX = 20.0f;
constexpr float kBarY = 580.0f;
constexpr float kBarWidth = 200.0f;
constexpr float kBarHeight = 16.0f;

constexpr float kBlockHalf = 0.4f;
constexpr float kTowerLeftX = 19.0f;
constexpr int kTowerColumns = 3;
constexpr int kTowerRows = 5;
constexpr float kKnockImpactSpeed = 0.1f;
constexpr float kBlockBreakImpulse = 10.0f;

constexpr float kLineThickness = 2.0f;
constexpr int kCircleSegments = 24;

constexpr float kBallRadius = 0.2f;
constexpr float kBallDensity = 3.0f;
constexpr float kBombBlastRadius = 2.5f;
constexpr float kBombBlastImpulse = 12.0f;

// Each fixture belongs to one category; its mask lists the categories it may collide with.
constexpr uint16 kCategoryGround = 0x0001;
constexpr uint16 kCategoryBlock = 0x0002;
constexpr uint16 kCategoryNormalBall = 0x0004;
constexpr uint16 kCategoryGhostBall = 0x0008;
constexpr uint16 kCategoryExitSensor = 0x0010;
constexpr uint16 kCategoryBomb = 0x0020;
constexpr uint16 kNormalBallMask = kCategoryGround | kCategoryBlock | kCategoryExitSensor;
constexpr uint16 kGhostBallMask = kCategoryGround | kCategoryExitSensor;
constexpr uint16 kBombMask = kCategoryGround | kCategoryBlock | kCategoryExitSensor;

enum class AmmoType { Normal, Ghost, Bomb };

constexpr float kWorldWidth = kWindowWidth / kPixelsPerMeter;
constexpr float kRemoveBelowY = -10.0f;
constexpr float kExitSensorDepth = 3.0f;
constexpr float kExitSensorHalfHeight = 1000.0f;

constexpr float kPreviewStep = 0.02f;
constexpr int kPreviewDots = 100;
constexpr float kDotSize = 4.0f;

constexpr int kShots = 5;
constexpr float kAmmoX = 24.0f;
constexpr float kAmmoY = 24.0f;
constexpr float kAmmoSize = 14.0f;
constexpr float kAmmoStep = 24.0f;

struct Block {
    b2Body* body;
    bool knocked;
};

struct PendingDetonation {
    b2Body* body;
    b2Vec2 position;
};

class CannonContactListener final : public b2ContactListener {
public:
    CannonContactListener(std::vector<Block>& blocks, const std::vector<b2Body*>& balls,
                          const std::vector<b2Fixture*>& exitSensors,
                          std::vector<b2Body*>& pendingBallRemovals,
                          std::vector<Block*>& pendingBlockDestructions,
                          std::vector<PendingDetonation>& pendingDetonations)
        : blocks_(blocks),
          balls_(balls),
          exitSensors_(exitSensors),
          pendingBallRemovals_(pendingBallRemovals),
          pendingBlockDestructions_(pendingBlockDestructions),
          pendingDetonations_(pendingDetonations) {}

    void BeginContact(b2Contact* contact) override {
        // Contact callbacks run during world.Step, so queue body destruction and explosions for
        // the main loop to process after Box2D unlocks the world.
        b2Fixture* fixtureA = contact->GetFixtureA();
        b2Fixture* fixtureB = contact->GetFixtureB();
        b2Body* bodyA = fixtureA->GetBody();
        b2Body* bodyB = fixtureB->GetBody();
        if (isExitSensor(fixtureA) && isBall(bodyB)) {
            queueBallRemoval(bodyB);
        }
        if (isExitSensor(fixtureB) && isBall(bodyA)) {
            queueBallRemoval(bodyA);
        }
        if (isBomb(fixtureA) && !fixtureB->IsSensor()) {
            queueDetonation(bodyA);
        }
        if (isBomb(fixtureB) && !fixtureA->IsSensor()) {
            queueDetonation(bodyB);
        }

        Block* blockA = findBlock(bodyA);
        Block* blockB = findBlock(bodyB);

        if (blockA && isBall(bodyB)) {
            blockA->knocked = true;
        }
        if (blockB && isBall(bodyA)) {
            blockB->knocked = true;
        }

        // A newly started contact can continue a chain from a block already counted as knocked.
        markChainContact(blockA, blockB);
    }

    void PreSolve(b2Contact* contact, const b2Manifold*) override {
        // Use velocity along the contact normal to distinguish a real block-to-block impact from
        // bodies moving apart; the normal's direction depends on fixture order.
        Block* blockA = findBlock(contact->GetFixtureA()->GetBody());
        Block* blockB = findBlock(contact->GetFixtureB()->GetBody());
        if (!blockA || !blockB || (!blockA->knocked && !blockB->knocked) ||
            contact->GetManifold()->pointCount == 0) {
            return;
        }

        b2WorldManifold worldManifold;
        contact->GetWorldManifold(&worldManifold);
        const b2Vec2 velocityA = contact->GetFixtureA()->GetBody()->GetLinearVelocityFromWorldPoint(
            worldManifold.points[0]);
        const b2Vec2 velocityB = contact->GetFixtureB()->GetBody()->GetLinearVelocityFromWorldPoint(
            worldManifold.points[0]);
        const float relativeImpactSpeed =
            b2Dot(velocityA - velocityB, worldManifold.normal);

        if (blockA->knocked && relativeImpactSpeed > kKnockImpactSpeed) {
            blockB->knocked = true;
        }
        if (blockB->knocked && relativeImpactSpeed < -kKnockImpactSpeed) {
            blockA->knocked = true;
        }
    }

    void PostSolve(b2Contact* contact, const b2ContactImpulse* impulse) override {
        // Sum the solver's normal impulses across contact points to measure impact strength.
        float totalNormalImpulse = 0.0f;
        for (int32 i = 0; i < impulse->count; ++i) {
            totalNormalImpulse += impulse->normalImpulses[i];
        }
        if (totalNormalImpulse < kBlockBreakImpulse) {
            return;
        }

        b2Body* bodyA = contact->GetFixtureA()->GetBody();
        b2Body* bodyB = contact->GetFixtureB()->GetBody();
        Block* blockA = findBlock(bodyA);
        Block* blockB = findBlock(bodyB);
        if (blockA && isBall(bodyB) && !isBomb(contact->GetFixtureB())) {
            queueBlockDestruction(blockA);
        }
        if (blockB && isBall(bodyA) && !isBomb(contact->GetFixtureA())) {
            queueBlockDestruction(blockB);
        }
    }

private:
    Block* findBlock(const b2Body* body) {
        for (Block& block : blocks_) {
            if (block.body && block.body == body) {
                return &block;
            }
        }
        return nullptr;
    }

    bool isBall(const b2Body* body) const {
        return std::find(balls_.begin(), balls_.end(), body) != balls_.end();
    }

    static bool isBomb(const b2Fixture* fixture) {
        return (fixture->GetFilterData().categoryBits & kCategoryBomb) != 0;
    }

    bool isExitSensor(const b2Fixture* fixture) const {
        return std::find(exitSensors_.begin(), exitSensors_.end(), fixture) != exitSensors_.end();
    }

    void queueBallRemoval(b2Body* ball) {
        // A ball may overlap multiple exit fixtures, but should only be destroyed once.
        if (std::find(pendingBallRemovals_.begin(), pendingBallRemovals_.end(), ball) ==
            pendingBallRemovals_.end()) {
            pendingBallRemovals_.push_back(ball);
        }
    }

    void queueDetonation(b2Body* bomb) {
        // Save the impact position before removal, and deduplicate simultaneous fixture contacts.
        const auto detonation = std::find_if(
            pendingDetonations_.begin(), pendingDetonations_.end(),
            [bomb](const PendingDetonation& pending) { return pending.body == bomb; });
        if (detonation == pendingDetonations_.end()) {
            pendingDetonations_.push_back({bomb, bomb->GetPosition()});
            queueBallRemoval(bomb);
        }
    }

    void queueBlockDestruction(Block* block) {
        block->knocked = true;
        if (std::find(pendingBlockDestructions_.begin(), pendingBlockDestructions_.end(), block) ==
            pendingBlockDestructions_.end()) {
            pendingBlockDestructions_.push_back(block);
        }
    }

    static void markChainContact(Block* blockA, Block* blockB) {
        if (blockA && blockB) {
            if (blockA->knocked) {
                blockB->knocked = true;
            }
            if (blockB->knocked) {
                blockA->knocked = true;
            }
        }
    }

    std::vector<Block>& blocks_;
    const std::vector<b2Body*>& balls_;
    const std::vector<b2Fixture*>& exitSensors_;
    std::vector<b2Body*>& pendingBallRemovals_;
    std::vector<Block*>& pendingBlockDestructions_;
    std::vector<PendingDetonation>& pendingDetonations_;
};

class BlastQueryCallback final : public b2QueryCallback {
public:
    explicit BlastQueryCallback(std::vector<Block>& blocks) : blocks_(blocks) {}

    bool ReportFixture(b2Fixture* fixture) override {
        // QueryAABB reports fixtures, so collect each owning block only once.
        Block* block = findBlock(fixture->GetBody());
        if (block && std::find(candidates_.begin(), candidates_.end(), block) == candidates_.end()) {
            candidates_.push_back(block);
        }
        return true;
    }

    const std::vector<Block*>& candidates() const { return candidates_; }

private:
    Block* findBlock(const b2Body* body) {
        for (Block& block : blocks_) {
            if (block.body == body) {
                return &block;
            }
        }
        return nullptr;
    }

    std::vector<Block>& blocks_;
    std::vector<Block*> candidates_;
};

void detonateBomb(b2World& world, std::vector<Block>& blocks, b2Vec2 position) {
    // The AABB cheaply narrows the search; the radial distance check below defines the true blast.
    b2AABB blastBounds;
    blastBounds.lowerBound.Set(position.x - kBombBlastRadius, position.y - kBombBlastRadius);
    blastBounds.upperBound.Set(position.x + kBombBlastRadius, position.y + kBombBlastRadius);

    BlastQueryCallback callback(blocks);
    world.QueryAABB(&callback, blastBounds);
    for (Block* block : callback.candidates()) {
        if (!block->body) {
            continue;
        }

        b2Vec2 direction = block->body->GetWorldCenter() - position;
        const float distance = direction.Length();
        if (distance <= 0.0f || distance > kBombBlastRadius) {
            continue;
        }

        block->knocked = true;
        // Scale the impulse linearly to zero at the blast edge, then apply it radially outward.
        const float falloff = 1.0f - distance / kBombBlastRadius;
        direction *= kBombBlastImpulse * falloff / distance;
        block->body->ApplyLinearImpulseToCenter(direction, true);
    }
}

class ClosestRayCastCallback final : public b2RayCastCallback {
public:
    explicit ClosestRayCastCallback(uint16 allowedCategories)
        : allowedCategories_(allowedCategories) {}

    float ReportFixture(b2Fixture* fixture, const b2Vec2& point, const b2Vec2&,
                        float fraction) override {
        // Ignore sensors and categories this ammo cannot hit; returning the hit fraction clips
        // later ray tests to the closest valid fixture on this trajectory segment.
        if (fixture->IsSensor() ||
            (fixture->GetFilterData().categoryBits & allowedCategories_) == 0) {
            return -1.0f;
        }
        fixture_ = fixture;
        point_ = point;
        return fraction;
    }

    bool hit() const { return fixture_ != nullptr; }
    b2Vec2 point() const { return point_; }

private:
    uint16 allowedCategories_;
    b2Fixture* fixture_ = nullptr;
    b2Vec2 point_ = b2Vec2_zero;
};

float metersToPixelsX(float xMeters) {
    return xMeters * kPixelsPerMeter;
}

float metersToPixelsY(float yMeters) {
    // Physics y grows upward, but window coordinates grow downward.
    return kWindowHeight - yMeters * kPixelsPerMeter;
}

float pixelsToMetersX(float xPixels) {
    return xPixels / kPixelsPerMeter;
}

float pixelsToMetersY(float yPixels) {
    return (kWindowHeight - yPixels) / kPixelsPerMeter;
}

void drawBoxBody(const b2Body* body, float halfWidth, float halfHeight, float r, float g,
                 float b) {
    b2Vec2 position = body->GetPosition();
    gfx::drawBox(metersToPixelsX(position.x), metersToPixelsY(position.y),
                 halfWidth * 2.0f * kPixelsPerMeter, halfHeight * 2.0f * kPixelsPerMeter,
                 -body->GetAngle(), r, g, b);
}

b2Body* createStaticBox(b2World& world, float x, float y, float halfWidth, float halfHeight) {
    b2BodyDef bodyDef;
    bodyDef.position.Set(x, y);
    b2Body* body = world.CreateBody(&bodyDef);

    b2PolygonShape shape;
    shape.SetAsBox(halfWidth, halfHeight);

    b2FixtureDef fixtureDef;
    fixtureDef.shape = &shape;
    fixtureDef.friction = 0.6f;
    fixtureDef.filter.categoryBits = kCategoryGround;
    fixtureDef.filter.maskBits =
        kCategoryBlock | kCategoryNormalBall | kCategoryGhostBall | kCategoryBomb;
    body->CreateFixture(&fixtureDef);

    return body;
}

b2Fixture* createStaticSensorBox(b2World& world, float x, float y, float halfWidth,
                                 float halfHeight) {
    b2BodyDef bodyDef;
    bodyDef.position.Set(x, y);
    b2Body* body = world.CreateBody(&bodyDef);

    b2PolygonShape shape;
    shape.SetAsBox(halfWidth, halfHeight);

    b2FixtureDef fixtureDef;
    fixtureDef.shape = &shape;
    // Sensors report overlap without pushing or stopping the projectile.
    fixtureDef.isSensor = true;
    fixtureDef.filter.categoryBits = kCategoryExitSensor;
    fixtureDef.filter.maskBits = kCategoryNormalBall | kCategoryGhostBall | kCategoryBomb;
    return body->CreateFixture(&fixtureDef);
}

b2Vec2 muzzlePoint(float angle) {
    return b2Vec2(kPivotX + kBarrelLength * std::cos(angle),
                  kPivotY + kBarrelLength * std::sin(angle));
}

void drawBarrel(float angle) {
    gfx::drawBox(metersToPixelsX(kPivotX + 0.5f * kBarrelLength * std::cos(angle)),
                 metersToPixelsY(kPivotY + 0.5f * kBarrelLength * std::sin(angle)),
                 kBarrelLength * kPixelsPerMeter, kBarrelHalfThickness * 2.0f * kPixelsPerMeter,
                 -angle, 0.83f, 0.43f, 0.2f);
}

void drawMuzzle(float angle, AmmoType ammoType) {
    b2Vec2 muzzle = muzzlePoint(angle);
    float r = 0.98f;
    float g = 0.72f;
    float b = 0.24f;
    if (ammoType == AmmoType::Ghost) {
        r = 0.2f;
        g = 0.9f;
        b = 1.0f;
    } else if (ammoType == AmmoType::Bomb) {
        r = 0.95f;
        g = 0.25f;
        b = 0.3f;
    }
    gfx::drawBox(metersToPixelsX(muzzle.x), metersToPixelsY(muzzle.y), kMuzzleSize, kMuzzleSize,
                 0.0f, r, g, b);
}

void drawPowerBar(float power) {
    float fraction = (power - kMinPower) / (kMaxPower - kMinPower);
    gfx::drawBox(kBarX + kBarWidth * 0.5f, kBarY, kBarWidth, kBarHeight, 0.0f, 0.25f, 0.25f,
                 0.3f);
    gfx::drawBox(kBarX + kBarWidth * fraction * 0.5f, kBarY, kBarWidth * fraction, kBarHeight,
                 0.0f, 0.31f, 0.76f, 0.97f);
}

void buildTower(b2World& world, std::vector<Block>& blocks) {
    for (int column = 0; column < kTowerColumns; ++column) {
        for (int row = 0; row < kTowerRows; ++row) {
            b2BodyDef bodyDef;
            bodyDef.type = b2_dynamicBody;
            bodyDef.position.Set(kTowerLeftX + (column + 0.5f) * 2.0f * kBlockHalf,
                                 kGroundTop + (row + 0.5f) * 2.0f * kBlockHalf);
            b2Body* body = world.CreateBody(&bodyDef);

            b2PolygonShape shape;
            shape.SetAsBox(kBlockHalf, kBlockHalf);

            b2FixtureDef fixtureDef;
            fixtureDef.shape = &shape;
            fixtureDef.density = 1.0f;
            fixtureDef.friction = 0.6f;
            fixtureDef.restitution = 0.0f;
            fixtureDef.filter.categoryBits = kCategoryBlock;
            fixtureDef.filter.maskBits =
                kCategoryGround | kCategoryBlock | kCategoryNormalBall | kCategoryBomb;
            body->CreateFixture(&fixtureDef);

            blocks.push_back({body, false});
        }
    }
}

// A line is a thin box laid between two points.
void drawLine(b2Vec2 start, b2Vec2 end, float r, float g, float b) {
    float x1 = metersToPixelsX(start.x);
    float y1 = metersToPixelsY(start.y);
    float x2 = metersToPixelsX(end.x);
    float y2 = metersToPixelsY(end.y);
    float dx = x2 - x1;
    float dy = y2 - y1;
    gfx::drawBox((x1 + x2) * 0.5f, (y1 + y2) * 0.5f, std::sqrt(dx * dx + dy * dy) + kLineThickness,
                 kLineThickness, std::atan2(dy, dx), r, g, b);
}

void drawCircle(b2Vec2 center, float radius, float r, float g, float b) {
    for (int i = 0; i < kCircleSegments; ++i) {
        float a1 = 2.0f * kPi * i / kCircleSegments;
        float a2 = 2.0f * kPi * (i + 1) / kCircleSegments;
        drawLine(b2Vec2(center.x + radius * std::cos(a1), center.y + radius * std::sin(a1)),
                 b2Vec2(center.x + radius * std::cos(a2), center.y + radius * std::sin(a2)), r, g,
                 b);
    }
}

b2Body* createBall(b2World& world, b2Vec2 position, AmmoType ammoType) {
    b2BodyDef bodyDef;
    bodyDef.type = b2_dynamicBody;
    bodyDef.position = position;
    // Without this, a fast ball can jump over a thin body in one step.
    bodyDef.bullet = true;
    // Box2D has no rolling friction. Without this the ball rolls forever and never sleeps.
    bodyDef.angularDamping = 5.0f;
    b2Body* body = world.CreateBody(&bodyDef);

    b2CircleShape shape;
    shape.m_radius = kBallRadius;

    b2FixtureDef fixtureDef;
    fixtureDef.shape = &shape;
    fixtureDef.density = kBallDensity;
    fixtureDef.friction = 0.4f;
    fixtureDef.restitution = 0.2f;
    if (ammoType == AmmoType::Ghost) {
        fixtureDef.filter.categoryBits = kCategoryGhostBall;
        fixtureDef.filter.maskBits = kGhostBallMask;
    } else if (ammoType == AmmoType::Bomb) {
        fixtureDef.filter.categoryBits = kCategoryBomb;
        fixtureDef.filter.maskBits = kBombMask;
    } else {
        fixtureDef.filter.categoryBits = kCategoryNormalBall;
        fixtureDef.filter.maskBits = kNormalBallMask;
    }
    body->CreateFixture(&fixtureDef);

    return body;
}

void drawArcPreview(const b2World& world, float angle, float power, AmmoType ammoType) {
    b2Vec2 start = muzzlePoint(angle);
    b2Vec2 previous = start;
    float vx = power * std::cos(angle);
    float vy = power * std::sin(angle);
    for (int i = 1; i <= kPreviewDots; ++i) {
        // Raycast consecutive samples so the query follows the curved path instead of a chord.
        float t = i * kPreviewStep;
        b2Vec2 current(start.x + vx * t, start.y + vy * t - 0.5f * kGravity * t * t);

        const uint16 allowedCategories = ammoType == AmmoType::Ghost
                                             ? kCategoryGround
                                             : kCategoryGround | kCategoryBlock;
        ClosestRayCastCallback callback(allowedCategories);
        world.RayCast(&callback, previous, current);
        if (callback.hit()) {
            const b2Vec2 hitPoint = callback.point();
            gfx::drawBox(metersToPixelsX(hitPoint.x), metersToPixelsY(hitPoint.y), kDotSize,
                         kDotSize, 0.0f, 1.0f, 1.0f, 1.0f);
            break;
        }
        if (current.y < kGroundTop || current.x > kWorldWidth) {
            break;
        }

        gfx::drawBox(metersToPixelsX(current.x), metersToPixelsY(current.y), kDotSize, kDotSize,
                     0.0f, 1.0f, 1.0f, 1.0f);
        previous = current;
    }
}

bool isSettled(const b2World& world) {
    for (const b2Body* body = world.GetBodyList(); body; body = body->GetNext()) {
        // A body that fell out of the world does not count.
        if (body->GetType() == b2_dynamicBody && body->IsAwake() &&
            body->GetPosition().y > kRemoveBelowY) {
            return false;
        }
    }
    return true;
}
}  // namespace

int main() {
    try {
        gfx::GlfwContext glfw;
        glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);
        gfx::Window window({.width = kWindowWidth, .height = kWindowHeight, .title = "Box2D"});
        gfx::initDraw(kWindowWidth, kWindowHeight);

        b2World world(b2Vec2(0.0f, -kGravity));

        b2Body* ground =
            createStaticBox(world, kGroundX, kGroundY, kGroundHalfWidth, kGroundHalfHeight);
        b2Body* base = createStaticBox(world, kPivotX, kPivotY - kBaseHalfHeight, kBaseHalfWidth,
                                       kBaseHalfHeight);

        std::vector<b2Fixture*> exitSensors;
        const float sideSensorHalfWidth = kExitSensorDepth * 0.5f;
        exitSensors.push_back(createStaticSensorBox(
            world, -kBallRadius - sideSensorHalfWidth, 0.0f, sideSensorHalfWidth,
            kExitSensorHalfHeight));
        exitSensors.push_back(createStaticSensorBox(
            world, kWorldWidth + kBallRadius + sideSensorHalfWidth, 0.0f, sideSensorHalfWidth,
            kExitSensorHalfHeight));
        const float bottomSensorHalfWidth = kWorldWidth * 0.5f + sideSensorHalfWidth + kBallRadius;
        exitSensors.push_back(createStaticSensorBox(
            world, kWorldWidth * 0.5f,
            kRemoveBelowY - kBallRadius - sideSensorHalfWidth, bottomSensorHalfWidth,
            sideSensorHalfWidth));

        std::vector<Block> blocks;
        buildTower(world, blocks);

        std::vector<b2Body*> balls;
        std::vector<b2Body*> pendingBallRemovals;
        std::vector<Block*> pendingBlockDestructions;
        std::vector<PendingDetonation> pendingDetonations;
        CannonContactListener contactListener(blocks, balls, exitSensors, pendingBallRemovals,
                                               pendingBlockDestructions, pendingDetonations);
        world.SetContactListener(&contactListener);

        glClearColor(0.06f, 0.09f, 0.16f, 1.0f);

        float power = kMinPower;
        bool charging = false;
        int shotsLeft = kShots;
        bool gameOver = false;
        bool rWasDown = false;
        AmmoType selectedAmmo = AmmoType::Normal;
        std::string lastTitle;

        double previousTime = glfwGetTime();
        float accumulator = 0.0f;

        while (!window.shouldClose()) {
            gfx::processInput(window);

            double now = glfwGetTime();
            float frameTime = std::min(static_cast<float>(now - previousTime), kMaxFrameTime);
            previousTime = now;

            bool rDown = window.isKeyPressed(GLFW_KEY_R);
            if (rDown && !rWasDown) {
                for (const Block& block : blocks) {
                    if (block.body) {
                        world.DestroyBody(block.body);
                    }
                }
                blocks.clear();
                pendingBallRemovals.clear();
                pendingBlockDestructions.clear();
                pendingDetonations.clear();
                buildTower(world, blocks);
                for (b2Body* ball : balls) {
                    world.DestroyBody(ball);
                }
                balls.clear();
                shotsLeft = kShots;
                gameOver = false;
                charging = false;
                power = kMinPower;
            }
            rWasDown = rDown;

            if (window.isKeyPressed(GLFW_KEY_1)) {
                selectedAmmo = AmmoType::Normal;
            } else if (window.isKeyPressed(GLFW_KEY_2)) {
                selectedAmmo = AmmoType::Ghost;
            } else if (window.isKeyPressed(GLFW_KEY_3)) {
                selectedAmmo = AmmoType::Bomb;
            }

            double mouseX = 0.0, mouseY = 0.0;
            window.getCursorPosition(mouseX, mouseY);
            float dx = pixelsToMetersX(static_cast<float>(mouseX)) - kPivotX;
            float dy = pixelsToMetersY(static_cast<float>(mouseY)) - kPivotY;
            float aimAngle = std::clamp(std::atan2(dy, dx), kMinAngle, kMaxAngle);

            bool mouseDown = window.isMouseButtonPressed(GLFW_MOUSE_BUTTON_LEFT);
            if (mouseDown && shotsLeft > 0 && !gameOver) {
                charging = true;
                power = std::min(power + kChargeRate * frameTime, kMaxPower);
            } else if (charging && !mouseDown) {
                b2Body* ball = createBall(world, muzzlePoint(aimAngle), selectedAmmo);
                float impulse = ball->GetMass() * power;
                ball->ApplyLinearImpulseToCenter(
                    b2Vec2(impulse * std::cos(aimAngle), impulse * std::sin(aimAngle)), true);
                balls.push_back(ball);
                --shotsLeft;
                charging = false;
                power = kMinPower;
            }

            accumulator += frameTime;
            while (accumulator >= kStepDt) {
                world.Step(kStepDt, kVelocityIterations, kPositionIterations);
                // Resolve queued world changes only after Step, while Box2D is no longer locked.
                for (const PendingDetonation& detonation : pendingDetonations) {
                    detonateBomb(world, blocks, detonation.position);
                }
                pendingDetonations.clear();
                for (b2Body* ball : pendingBallRemovals) {
                    const auto ballIt = std::find(balls.begin(), balls.end(), ball);
                    if (ballIt != balls.end()) {
                        world.DestroyBody(ball);
                        balls.erase(ballIt);
                    }
                }
                pendingBallRemovals.clear();
                for (Block* block : pendingBlockDestructions) {
                    if (block->body) {
                        world.DestroyBody(block->body);
                        block->body = nullptr;
                    }
                }
                pendingBlockDestructions.clear();
                accumulator -= kStepDt;
            }

            int knockedCount = 0;
            for (Block& block : blocks) {
                if (block.knocked) {
                    ++knockedCount;
                }
            }

            // Keep destroyed blocks in the vector (with a null body) so the target total stays fixed.
            bool won = knockedCount == static_cast<int>(blocks.size());
            bool lost = !won && shotsLeft == 0 && isSettled(world);
            gameOver = won || lost;
            if (gameOver) {
                charging = false;
                power = kMinPower;
            }

            const char* ammoName = selectedAmmo == AmmoType::Ghost
                                       ? "ghost"
                                       : selectedAmmo == AmmoType::Bomb ? "bomb" : "normal";
            std::string title = std::string("Cannon | ammo: ") + ammoName + " | shots: " +
                                std::to_string(shotsLeft) +
                                " | knocked: " + std::to_string(knockedCount) + "/" +
                                std::to_string(blocks.size());
            if (won) {
                title += " | WIN";
            } else if (lost) {
                title += " | LOSE";
            }
            if (title != lastTitle) {
                glfwSetWindowTitle(glfwGetCurrentContext(), title.c_str());
                lastTitle = title;
            }

            glClear(GL_COLOR_BUFFER_BIT);

            drawBoxBody(ground, kGroundHalfWidth, kGroundHalfHeight, 0.25f, 0.38f, 0.32f);
            drawBoxBody(base, kBaseHalfWidth, kBaseHalfHeight, 0.15f, 0.2f, 0.3f);
            drawBarrel(aimAngle);
            drawMuzzle(aimAngle, selectedAmmo);
            drawPowerBar(power);
            drawArcPreview(world, aimAngle, power, selectedAmmo);
            for (int i = 0; i < shotsLeft; ++i) {
                gfx::drawBox(kAmmoX + i * kAmmoStep, kAmmoY, kAmmoSize, kAmmoSize, 0.0f, 1.0f,
                             0.4f, 0.4f);
            }
            for (const Block& block : blocks) {
                if (!block.body) {
                    continue;
                }
                float r = 1.0f, g = 0.6f, b = 0.2f;
                if (block.knocked) {
                    r = 0.4f;
                    g = 0.9f;
                    b = 0.5f;
                } else if (!block.body->IsAwake()) {
                    r = 0.55f;
                    g = 0.33f;
                    b = 0.12f;
                }
                drawBoxBody(block.body, kBlockHalf, kBlockHalf, r, g, b);
            }
            for (const b2Body* ball : balls) {
                const uint16 category = ball->GetFixtureList()->GetFilterData().categoryBits;
                const float r = category == kCategoryBomb ? 0.2f : 1.0f;
                const float g = category == kCategoryBomb ? 0.2f : 0.4f;
                const float b = category == kCategoryBomb ? 0.2f : 0.4f;
                drawCircle(ball->GetPosition(), kBallRadius, r, g, b);
            }

            window.swapBuffers();
            window.pollEvents();
        }

        gfx::shutdownDraw();
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}