use std::sync::Mutex;

use rapier3d::prelude::*;

#[derive(Default)]
struct EventQueue {
    #[allow(dead_code)]
    collision: Vec<CollisionEvent>,
    contact: Mutex<Vec<ContactForceEvent>>,
}

impl EventHandler for EventQueue {
    fn handle_collision_event(
        &self,
        _bodies: &RigidBodySet,
        _colliders: &ColliderSet,
        _event: CollisionEvent,
        _contact_pair: Option<&ContactPair>,
    ) {
    }

    fn handle_contact_force_event(
        &self,
        _dt: f32,
        _bodies: &RigidBodySet,
        _colliders: &ColliderSet,
        ContactPair {
            collider1,
            collider2,
            ..
        }: &ContactPair,
        _total_force_magnitude: f32,
    ) {
        self.contact.lock().unwrap().push(ContactForceEvent {
            collider1: *collider1,
            collider2: *collider2,
            total_force: Default::default(),
            total_force_magnitude: Default::default(),
            max_force_direction: Default::default(),
            max_force_magnitude: Default::default(),
        })
    }
}

fn main() {
    let mut rigid_body_set = RigidBodySet::new();
    let mut collider_set = ColliderSet::new();
    let event_queue = EventQueue::default();
    let mut physics_pipeline = PhysicsPipeline::new();

    // Ground (static)
    let ground = RigidBodyBuilder::fixed()
        .translation(vector![0.0, 0.0, 0.0])
        .build();
    let ground_collider = ColliderBuilder::cuboid(10.0, 0.5, 10.0)
        .active_events(ActiveEvents::CONTACT_FORCE_EVENTS)
        .contact_force_event_threshold(0.0)
        .build();
    let ground_handle = rigid_body_set.insert(ground);
    collider_set.insert_with_parent(ground_collider, ground_handle, &mut rigid_body_set);

    // Falling box (dynamic)
    let box_body = RigidBodyBuilder::dynamic()
        .translation(vector![0.0, 5.0, 0.0])
        .additional_mass(1.0)
        .build();
    let box_collider = ColliderBuilder::cuboid(0.5, 0.5, 0.5)
        .active_events(ActiveEvents::CONTACT_FORCE_EVENTS)
        .contact_force_event_threshold(0.0)
        .build();
    let box_handle = rigid_body_set.insert(box_body);
    collider_set.insert_with_parent(box_collider, box_handle, &mut rigid_body_set);

    // Simulation loop
    for i in 0..100 {
        println!("step [{i}]");
        physics_pipeline.step(
            &vector![0.0, -9.81, 0.0],
            &IntegrationParameters::default(),
            &mut Default::default(),
            &mut BroadPhaseBvh::new(),
            &mut NarrowPhase::new(),
            &mut rigid_body_set,
            &mut collider_set,
            &mut Default::default(),
            &mut Default::default(),
            &mut CCDSolver::new(),
            &(),
            &event_queue,
        );

        event_queue
            .contact
            .lock()
            .unwrap()
            .drain(..)
            .for_each(|e| println!("{e:?}"))
    }
}
