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
    let mut collision_pipeline = CollisionPipeline::new();

    // Ground (static)
    let ground = RigidBodyBuilder::fixed()
        .translation(vector![0.0, -1.0, 0.0])
        .build();
    let ground_collider = ColliderBuilder::cuboid(10.0, 10.0, 10.0)
        .active_events(ActiveEvents::CONTACT_FORCE_EVENTS)
        .contact_force_event_threshold(0.0)
        .build();
    let ground_handle = rigid_body_set.insert(ground);
    collider_set.insert_with_parent(ground_collider, ground_handle, &mut rigid_body_set);

    // Falling box (dynamic)
    let box_body = RigidBodyBuilder::dynamic()
        .translation(vector![0.0, 0.0, 0.0])
        .additional_mass(1.0)
        .build();
    let box_collider = ColliderBuilder::cuboid(0.5, 0.5, 0.5)
        .translation(vector![0.0, 0.1, 0.0])
        .active_events(ActiveEvents::CONTACT_FORCE_EVENTS)
        .contact_force_event_threshold(0.0)
        .build();
    let box_handle = rigid_body_set.insert(box_body);
    collider_set.insert_with_parent(box_collider, box_handle, &mut rigid_body_set);

    let mut broad_phase: BroadPhaseBvh = Default::default();
    let mut narrow_phase: NarrowPhase = Default::default();
    let mut bodies: RigidBodySet = Default::default();
    let mut colliders: ColliderSet = Default::default();

    // Simulation loop
    collision_pipeline.step(
        0.1,
        &mut broad_phase,
        &mut narrow_phase,
        &mut bodies,
        &mut colliders,
        &(),
        &event_queue,
    );

    rigid_body_set.iter().for_each(|(_, body)| {
        println!(
            "{:?}",
            (
                //
                body.body_type(),
                format!("colliders={}", body.colliders().len()),
                body.center_of_mass(),
            )
        );
    });

    let events = event_queue
        .contact
        .lock()
        .unwrap()
        .drain(..)
        .collect::<Vec<_>>();

    println!("EVENTS:\n{events:#?}");
}
