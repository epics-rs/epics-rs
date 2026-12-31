//! # C reference pins
//!
//! Every `file.c:NNN` citation in this crate resolves at the tree and revision
//! below, not at whatever that tree's working copy holds today. These trees are
//! checked out on local branches here and run ahead of their pins.
//!
//! | tree | pinned revision |
//! | --- | --- |
//! | `pvxs` | `1.5.1-42-gb568e93` |
//! | `epics-base` | `R7.0.10` |
//!
//! **Resolve by symbol at the pin; the line is a hint.** Find the named
//! function, struct, macro or field first, and treat the line number as a hint
//! that has to land inside that construct. Three cases follow:
//!
//! 1. Construct at the pin, line lands in it — the citation is exact. A
//!    reference checkout ahead of the pin will disagree; that disagreement is
//!    the checkout's, not the citation's.
//! 2. Construct at the pin, line lands outside it — line drift. Keep the
//!    symbol and move the line to the pin's.
//! 3. Construct absent at the pin — the citation means code added after it,
//!    and is NOT moved onto the pin, where it would point at lines that do not
//!    exist. It names the revision it means inline, beside the line span: the
//!    upstream PR and commit, and that both are later than the pin this table
//!    gives. `epics-libcom-rs` already carries that form.
//!
//! Every pin above passes `git merge-base --is-ancestor <pin> origin/<default>`
//! in its own tree, which is the test a pin has to meet. A `git describe`
//! string names an exact commit and is worth as much as a tag; what
//! disqualifies a revision is being reachable only from a fork branch or an
//! unmerged PR, because then it names nothing a reader outside this workspace
//! can fetch.
//!
//! Resolve each citation on its own. One sentence can cite two lines that are
//! right at different revisions, and a check run at either revision then
//! reports a single tidy error while vouching for the very citation the other
//! condemns.
//!
//! A row reading *no settled pin* means no revision has been agreed for that
//! tree: say which revision you read, and do not take its `HEAD` for the pin.
//! Citations into non-EPICS sources (libc, RTEMS, `rtems-libbsd`, vendored
//! third-party) are outside this table and carry no pin.

use proc_macro::TokenStream;
use proc_macro_crate::{FoundCrate, crate_name};
use quote::{quote, quote_spanned};
use syn::ext::IdentExt;
use syn::parse::Parse;
use syn::spanned::Spanned;
use syn::{Data, DeriveInput, Fields, ItemFn, Lit, parse_macro_input};

/// Resolve the path to the `runtime` module `#[epics_test]` expands into.
///
/// `runtime::task::test_block_on` is OWNED by `epics-libcom-rs`;
/// `epics_base_rs::runtime` is only `pub use epics_libcom_rs::{net, runtime}`.
/// Probing the owner first is what makes the expansion survive a consumer
/// whose `epics-base-rs` is optional: `proc_macro_crate` reads the manifest,
/// not the resolved feature set, so it finds a disabled optional dependency
/// and names a crate the build did not link. `asyn-rs`'s one `#[epics_test]`
/// was `E0433` under `--no-default-features` — which is that crate's own
/// embedded configuration (`scripts/rtems-check.sh:190-197`) — and no
/// spelling at the call site could fix it, because the crate name is emitted
/// by this function.
///
/// `epics-base-rs` and the `epics-rs` umbrella stay in the chain below for a
/// consumer that has neither `epics-libcom-rs` nor a direct base dependency.
fn epics_runtime_path() -> proc_macro2::TokenStream {
    if let Ok(found) = crate_name("epics-libcom-rs") {
        return match found {
            FoundCrate::Itself => quote!(::epics_libcom_rs),
            FoundCrate::Name(name) => {
                let ident = proc_macro2::Ident::new(&name, proc_macro2::Span::call_site());
                quote!(::#ident)
            }
        };
    }
    epics_base_path()
}

/// Resolve the path to `epics_base_rs`, supporting both direct dependency
/// (`epics-base-rs`) and umbrella crate (`epics-rs`) usage.
///
/// Base-first, as [`epics_main`] has always resolved; [`epics_runtime_path`]
/// falls back to it.
fn epics_base_path() -> proc_macro2::TokenStream {
    if let Ok(found) = crate_name("epics-base-rs") {
        match found {
            // `crate` would be wrong everywhere except the library target
            // itself (an integration test or bin under the same package sees
            // `crate` as *its own* crate root), so refer to the library by
            // name; `epics-base-rs`'s `extern crate self as epics_base_rs;`
            // makes that name resolve inside the library target too.
            FoundCrate::Itself => quote!(::epics_base_rs),
            FoundCrate::Name(name) => {
                let ident = proc_macro2::Ident::new(&name, proc_macro2::Span::call_site());
                quote!(::#ident)
            }
        }
    } else if let Ok(found) = crate_name("epics-rs") {
        match found {
            FoundCrate::Itself => quote!(crate::base),
            FoundCrate::Name(name) => {
                let ident = proc_macro2::Ident::new(&name, proc_macro2::Span::call_site());
                quote!(::#ident::base)
            }
        }
    } else if let Ok(found) = crate_name("epics-libcom-rs") {
        // `epics_base_rs::runtime` is a re-export of `epics_libcom_rs::runtime`,
        // so for a consumer that only has the libcom layer — including
        // `epics-libcom-rs`'s own test suite, which cannot depend on
        // `epics-base-rs` without a cycle — the same expansions resolve
        // through the libcom path. Probed last so a crate with both deps
        // keeps the canonical `epics_base_rs` spelling.
        match found {
            FoundCrate::Itself => quote!(::epics_libcom_rs),
            FoundCrate::Name(name) => {
                let ident = proc_macro2::Ident::new(&name, proc_macro2::Span::call_site());
                quote!(::#ident)
            }
        }
    } else {
        quote!(::epics_base_rs)
    }
}

/// `#[epics_main]`'s arguments: none, or `worker_threads = N`.
struct MainArgs {
    worker_threads: Option<syn::LitInt>,
}

impl Parse for MainArgs {
    fn parse(input: syn::parse::ParseStream) -> syn::Result<Self> {
        if input.is_empty() {
            return Ok(Self {
                worker_threads: None,
            });
        }
        let key: syn::Ident = input.parse()?;
        if key != "worker_threads" {
            return Err(syn::Error::new_spanned(
                key,
                "#[epics_main] accepts only `worker_threads = N`",
            ));
        }
        input.parse::<syn::Token![=]>()?;
        let n: syn::LitInt = input.parse()?;
        if n.base10_parse::<usize>()? == 0 {
            return Err(syn::Error::new_spanned(n, "`worker_threads` must be > 0"));
        }
        if !input.is_empty() {
            return Err(input.error("#[epics_main] accepts only `worker_threads = N`"));
        }
        Ok(Self {
            worker_threads: Some(n),
        })
    }
}

/// Marks an `async fn main()` as an EPICS IOC entry point.
///
/// Builds the IOC runtime (`epics_base_rs::runtime::task::ioc_runtime_builder`)
/// without requiring the downstream crate to depend on tokio directly, and
/// runs it with `epics_base_rs::runtime::exit::run_main`.
///
/// # Restrictions
/// - Must be applied to `async fn main()` — no generics, no arguments.
/// - The one attribute argument is `worker_threads = N` (N > 0), the worker
///   count while `TOKIO_WORKER_THREADS` is not set; anything else,
///   `flavor = ...` included, is a compile error.
///
/// # Example
/// ```ignore
/// #[epics_main]
/// async fn main() -> CaResult<()> {
///     // ...
/// }
/// ```
#[proc_macro_attribute]
pub fn epics_main(attr: TokenStream, item: TokenStream) -> TokenStream {
    let MainArgs { worker_threads } = parse_macro_input!(attr as MainArgs);

    let input = parse_macro_input!(item as ItemFn);
    let sig = &input.sig;

    if sig.asyncness.is_none() {
        return syn::Error::new_spanned(sig.fn_token, "#[epics_main] requires `async fn`")
            .to_compile_error()
            .into();
    }
    if sig.ident != "main" {
        return syn::Error::new_spanned(&sig.ident, "#[epics_main] must be applied to `main`")
            .to_compile_error()
            .into();
    }
    if !sig.inputs.is_empty() {
        return syn::Error::new_spanned(&sig.inputs, "`main` must not take arguments")
            .to_compile_error()
            .into();
    }
    if !sig.generics.params.is_empty() || sig.generics.where_clause.is_some() {
        return syn::Error::new_spanned(&sig.generics, "`main` must not be generic")
            .to_compile_error()
            .into();
    }

    let attrs = &input.attrs;
    let vis = &input.vis;
    let ret = &sig.output;
    let body = &input.block;
    let base = epics_base_path();
    let workers = worker_threads
        .map(|n| quote!(.worker_threads(#base::runtime::task::main_worker_threads(#n))));

    quote! {
        #(#attrs)*
        #vis fn main() #ret {
            let runtime = #base::runtime::task::ioc_runtime_builder()
                #workers
                .build()
                .expect("failed to build tokio runtime");
            #base::runtime::exit::run_main(runtime, async move #body)
        }
    }
    .into()
}

/// Marks an async function as an EPICS test, driven by whichever backend the
/// build selected.
///
/// Expands to a plain `#[test]` whose body runs through
/// `epics_base_rs::runtime::task::test_block_on`: on the tokio backend that
/// is a fresh current-thread runtime (exactly what `#[tokio::test]` builds);
/// on the exec backend (`EPICS_RS_BUILD_EXEC_BACKEND=thread` / the RTEMS
/// target) the
/// test thread drives the future itself and spawns/sleeps land on the
/// background executor. Use this instead of `#[tokio::test]` for any test
/// whose body sticks to the `runtime::` abstractions — such a test needs no
/// backend gating and no `RTEMS-EXEC-MODEL-ALLOW` census entry. A body that
/// touches `tokio::net`/`tokio::time` directly still needs `#[tokio::test]`
/// plus a backend gate.
///
/// # Restrictions
/// - Must be applied to an `async fn` with no arguments and no generics.
/// - Does not accept attribute arguments.
///
/// # Example
/// ```ignore
/// #[epics_test]
/// async fn test_something() {
///     // ...
/// }
/// ```
#[proc_macro_attribute]
pub fn epics_test(attr: TokenStream, item: TokenStream) -> TokenStream {
    if !attr.is_empty() {
        return syn::Error::new(
            proc_macro2::Span::call_site(),
            "#[epics_test] does not accept arguments",
        )
        .to_compile_error()
        .into();
    }

    let input = parse_macro_input!(item as ItemFn);
    let sig = &input.sig;

    if sig.asyncness.is_none() {
        return syn::Error::new_spanned(sig.fn_token, "#[epics_test] requires `async fn`")
            .to_compile_error()
            .into();
    }
    if !sig.inputs.is_empty() {
        return syn::Error::new_spanned(&sig.inputs, "test functions must not take arguments")
            .to_compile_error()
            .into();
    }
    if !sig.generics.params.is_empty() || sig.generics.where_clause.is_some() {
        return syn::Error::new_spanned(&sig.generics, "test functions must not be generic")
            .to_compile_error()
            .into();
    }
    if input.attrs.iter().any(|a| a.path().is_ident("test")) {
        return syn::Error::new_spanned(
            input
                .attrs
                .iter()
                .find(|a| a.path().is_ident("test"))
                .unwrap(),
            "#[epics_test] already adds #[test]; remove the duplicate",
        )
        .to_compile_error()
        .into();
    }

    let attrs = &input.attrs;
    let vis = &input.vis;
    let name = &sig.ident;
    let ret = &sig.output;
    let body = &input.block;
    let base = epics_runtime_path();

    quote! {
        #[test]
        #(#attrs)*
        #vis fn #name() #ret {
            #base::runtime::task::test_block_on(async move #body)
        }
    }
    .into()
}

/// Derive macro that implements the `Record` trait for a struct.
///
/// Every member but a `#[state]` one is the field of the record type's `.dbd`
/// named as the member in upper case, and the `.dbd` types it: the member is
/// read and written through that field's storage class,
/// `dbd_generated::slots::<type>::<FIELD>` (`server::record::store`). A member
/// the `.dbd` does not declare, or whose Rust type its class cannot hold, does
/// not compile.
///
/// # Attributes
///
/// - `#[record(type = "ai")]` — sets the record type name
/// - `#[record(type = "ai", crate_path = "my_crate")]` — override crate path
/// - `#[record(type = "seq", init = seq_init_record)]` — emit
///   `Record::init_record` delegating to the named free function
///   (`fn(&mut Self, u8) -> CaResult<()>`), for a record type whose C
///   `init_record` does real work; omitted, the trait's no-op applies
/// - `#[record(type = "longin", monitor = longin_monitor)]` — emit
///   `Record::monitor` delegating to the named free function
///   (`fn(&mut Self, &mut Monitor<'_>)`), the record's C `monitor()`;
///   omitted, the trait's VAL deadband applies
/// - `#[record(type = "longin", dset_owns_udf_on_computed)]` — emit
///   `Record::rederives_udf_on_computed_read` returning `false`, for a record
///   whose C `process()` keeps `prec->udf = FALSE` inside `if (status == 0)`
///   and folds `2` into `0` only afterwards (or not at all); omitted, the
///   trait default `true` applies
/// - `#[record(type = "longin", seeds_trackers)]` — emit
///   `Record::seed_deadband_tracking` seeding MLST/ALST/LALM from VAL unless
///   the dset init failed, for a record whose C `init_record` ends
///   `if (status) return status; prec->mlst = prec->alst = prec->lalm =
///   prec->val`; omitted, the trait default (no seed) applies
/// - `#[record(type = "longin", soft_input_read_as = Long)]` — emit
///   `Record::soft_input_request` answering `LinkReadAs::Long` under every
///   soft DTYP, for a record whose soft dsets all hand INP's `dbGetLink` one
///   `dbrType`; omitted, the trait default (the record's own INP request)
///   applies. A name that is not a `LinkReadAs` variant does not compile:
///
/// ```compile_fail
/// use epics_macros_rs::EpicsRecord;
///
/// #[derive(EpicsRecord)]
/// #[record(type = "longin", crate_path = "epics_base_rs", soft_input_read_as = Lnog)]
/// struct Bad {
///     val: i32,
/// }
/// ```
/// - `#[record(type = "fanout", link_read_as(SELL = UShort))]` — emit
///   `Record::input_link_request` answering each named link's `LinkReadAs`
///   variant (C's `dbGetLink` `dbrType` for it) and `Native` for the rest
/// - `#[record(type = "seq", take_cycle_posted_fields = seq_take_posts)]` —
///   `Record::take_cycle_posted_fields` delegates to the named
///   `fn(&mut Self) -> CycleMarks` (`CycleHooks::CYCLE_POSTED`)
/// - `#[record(type = "longin", process_status = LONGIN_STATUS)]` —
///   `Record::process_status_rule` answers the named `ProcessStatusRule`
/// - `#[record(type = "fanout", stamp_point = AfterLinkWrites)]` —
///   `Record::stamp_point` answers the named `StampPoint` variant
/// - `#[record(type = "longin", spill(INP, HIHI))]` — the declared fields the
///   record keeps no member for, which the framework stores; emits
///   `Record::declared_store`, so a declared field neither a member nor named
///   here does not compile. `spill()` when there are none.
/// - `#[field(read_only)]` — a `SPC_NOMOD` member: `put_field` stores it, it
///   gets a `slot_ref` only, and the database's NOMOD gate refuses a client
///   put
/// - `#[state]` — a member the record keeps that is no field of its `.dbd`
///   (a C `process()` local that `monitor()` reads); the derive skips it
///
/// `longin`'s `HYST` is `DBF_LONG`, which no `String` holds:
///
/// ```compile_fail
/// use epics_macros_rs::EpicsRecord;
///
/// #[derive(EpicsRecord)]
/// #[record(type = "longin", crate_path = "epics_base_rs")]
/// struct Bad {
///     hyst: String,
/// }
/// ```
///
/// and `longin` declares no `NO_SUCH_FIELD`:
///
/// ```compile_fail
/// use epics_macros_rs::EpicsRecord;
///
/// #[derive(EpicsRecord)]
/// #[record(type = "longin", crate_path = "epics_base_rs")]
/// struct Bad {
///     no_such_field: i32,
/// }
/// ```
#[proc_macro_derive(EpicsRecord, attributes(record, field, state))]
pub fn derive_epics_record(input: TokenStream) -> TokenStream {
    let input = parse_macro_input!(input as DeriveInput);
    match impl_epics_record(&input) {
        Ok(ts) => ts.into(),
        Err(e) => e.to_compile_error().into(),
    }
}

/// `impl RecordFields` for a record type whose `impl Record` is written by
/// hand: the members' `get_field`/`put_field`/`link_text_ref`/`simm_cells`/
/// `cycle_cell` answers, each member stored through the class its `.dbd`
/// field declares, as [`EpicsRecord`](derive@EpicsRecord) stores it.
/// [`macro@record_impl`] on the `impl Record` fills in each of those methods
/// the impl does not write; one it writes falls back to the member answer
/// for the fields it does not special-case.
///
/// `#[record(type = "ai", crate_path = "epics_base_rs", slots = "path")]`
/// names the `.dbd` record type and, outside `epics-base-rs`, the crate and
/// the `dbd_generated::slots` module that declares it. A member that is no
/// field is `#[state]`; `#[field(accept(Long))]` adds a carrier `put` takes,
/// cast with `as`; `#[field(get = Self::get_x)]` and `#[field(put =
/// Self::put_x)]` serve the field through that method, in the member's place
/// among the others; `#[field(hand, get = ..)]` marks a member its class does
/// not store, served by its `get` hook and stored by its `put` hook, or by
/// none when it takes no put. `#[record(get_else = Self::f, put_else =
/// Self::g, link_else = Self::h)]` answers a name no member has, in place of
/// `None` and `FieldNotFound`.
#[proc_macro_derive(RecordFields, attributes(record, field, state))]
pub fn derive_record_fields(input: TokenStream) -> TokenStream {
    let input = parse_macro_input!(input as DeriveInput);
    match impl_record_fields(&input) {
        Ok(ts) => ts.into(),
        Err(e) => e.to_compile_error().into(),
    }
}

fn impl_record_fields(input: &DeriveInput) -> syn::Result<proc_macro2::TokenStream> {
    let name = &input.ident;
    let (mut record_type, mut crate_path, mut slots_path) = (None, None, None);
    let (mut get_else, mut put_else) = (None::<syn::Path>, None::<syn::Path>);
    let mut link_else = None::<syn::Path>;
    for attr in input.attrs.iter().filter(|a| a.path().is_ident("record")) {
        attr.parse_nested_meta(|meta| {
            if meta.path.is_ident("get_else") {
                get_else = Some(meta.value()?.parse()?);
                return Ok(());
            }
            if meta.path.is_ident("put_else") {
                put_else = Some(meta.value()?.parse()?);
                return Ok(());
            }
            if meta.path.is_ident("link_else") {
                link_else = Some(meta.value()?.parse()?);
                return Ok(());
            }
            let slot = if meta.path.is_ident("type") {
                &mut record_type
            } else if meta.path.is_ident("crate_path") {
                &mut crate_path
            } else if meta.path.is_ident("slots") {
                &mut slots_path
            } else {
                return Err(meta.error(
                    "expected `type`, `crate_path`, `slots`, `get_else`, `put_else` or `link_else`",
                ));
            };
            *slot = Some(meta.value()?.parse::<syn::LitStr>()?.value());
            Ok(())
        })?;
    }
    let record_type = record_type
        .ok_or_else(|| syn::Error::new_spanned(input, "missing #[record(type = \"...\")]"))?;
    let krate: proc_macro2::TokenStream = match &crate_path {
        Some(p) => p.parse()?,
        None => quote! { crate },
    };
    let record = quote!(#krate::server::record);
    let slots: proc_macro2::TokenStream = match &slots_path {
        Some(p) => p.parse()?,
        None => quote!(#record::dbd_generated::slots),
    };
    let rtype = proc_macro2::Ident::new(&record_type, proc_macro2::Span::call_site());
    let fields = match &input.data {
        Data::Struct(data) => match &data.fields {
            Fields::Named(fields) => fields,
            _ => {
                return Err(syn::Error::new_spanned(
                    input,
                    "RecordFields requires named fields",
                ));
            }
        },
        _ => {
            return Err(syn::Error::new_spanned(
                input,
                "RecordFields can only be derived for structs",
            ));
        }
    };
    let field_infos = parse_members(fields, true)?;
    let members = Members {
        record: record.clone(),
        slots: quote!(#slots::#rtype),
        fields: &field_infos,
    };

    let get_arms = members.get_arms();
    let put_arms = members.fields.iter().map(|fi| {
        let (epics_name, ident, ty) = (&fi.epics_name, &fi.ident, &fi.ty);
        if let Some(hook) = &fi.put {
            return (epics_name.clone(), quote!(#hook(self, #epics_name, value)));
        }
        if fi.hand {
            return (
                epics_name.clone(),
                quote!(Err(#krate::error::CaError::FieldNotFound(name.to_string()))),
            );
        }
        let put = members.store(fi, "put", quote!(&mut self.#ident, value, #epics_name));
        if fi.accept.is_empty() {
            return (epics_name.clone(), put);
        }
        let accept = &fi.accept;
        (
            epics_name.clone(),
            quote! {
                match value {
                    #(#krate::types::EpicsValue::#accept(v) => {
                        self.#ident = v as #ty;
                        Ok(())
                    })*
                    value => #put,
                }
            },
        )
    });
    let get_else = match &get_else {
        Some(f) => quote!(#f(self, name)),
        None => quote!(None),
    };
    let put_else = match &put_else {
        Some(f) => quote!(#f(self, name, value)),
        None => quote!(Err(#krate::error::CaError::FieldNotFound(name.to_string()))),
    };
    let link_else = match &link_else {
        Some(f) => quote!(#f(self, link_field)),
        None => quote!(None),
    };
    let get_member = members.lent_text(&krate, name_match(&ident("name"), get_arms, get_else));
    let put_member = name_match(&ident("name"), put_arms.collect(), put_else);
    let member_link_text = name_match(&ident("link_field"), members.link_text_arms(), link_else);
    let simm = members
        .simm_cells(input, "RecordFields")?
        .unwrap_or_else(|| quote!(None));
    // A cell no member stores is absent, as `EpicsRecord` has it, and one a
    // `hand` member stores is read by name; a struct storing none keeps the
    // trait default.
    let cycle_cells = members.cycle_cells();
    let cycle = if cycle_cells.iter().all(|(_, m)| m.is_none()) {
        quote! {
            match cell {
                #record::CycleCell::Val | #record::CycleCell::Oval => #record::CycleRead::ByName,
                cell => #record::CycleRead::of_field(
                    #record::Record::get_field(self, cell.name()),
                ),
            }
        }
    } else {
        let arms = cycle_cells.iter().map(|(variant, member)| {
            let read = match member {
                Some(fi) if !fi.hand => {
                    let ident = &fi.ident;
                    members.store(fi, "cycle_read", quote!(&self.#ident))
                }
                Some(_) => quote!(#record::CycleRead::ByName),
                None => quote!(#record::CycleRead::Absent),
            };
            quote! { #record::CycleCell::#variant => #read, }
        });
        quote! {
            match cell {
                #(#arms)*
            }
        }
    };

    Ok(quote! {
        impl #record::RecordFields for #name {
            #[inline(always)]
            fn get_member(&self, name: &str) -> Option<#krate::types::EpicsValue> {
                #get_member
            }

            #[inline(always)]
            fn put_member(
                &mut self,
                name: &str,
                value: #krate::types::EpicsValue,
            ) -> #krate::error::CaResult<()> {
                #put_member
            }

            #[inline(always)]
            fn member_link_text(&self, link_field: &str) -> Option<&[u8]> {
                #member_link_text
            }

            #[inline(always)]
            fn member_simm_cells(&self) -> Option<#record::SimmCells> {
                #simm
            }

            #[inline(always)]
            fn member_cycle_cell(&self, cell: #record::CycleCell) -> #record::CycleRead {
                #cycle
            }
        }
    })
}

/// On a hand-written `impl Record` of a [`RecordFields`](derive@RecordFields)
/// type: appends each of `get_field`, `put_field`, `link_text_ref`,
/// `simm_cells` and `cycle_cell` the impl does not write, answering from the
/// members. `#[record_impl(crate_path = "epics_base_rs")]` outside
/// `epics-base-rs`.
#[proc_macro_attribute]
pub fn record_impl(attr: TokenStream, item: TokenStream) -> TokenStream {
    let mut item = parse_macro_input!(item as syn::ItemImpl);
    let mut crate_path: Option<syn::LitStr> = None;
    let parser = syn::meta::parser(|meta| {
        if meta.path.is_ident("crate_path") {
            crate_path = Some(meta.value()?.parse()?);
            Ok(())
        } else {
            Err(meta.error("expected `crate_path`"))
        }
    });
    parse_macro_input!(attr with parser);
    let krate: proc_macro2::TokenStream = match &crate_path {
        Some(p) => match p.value().parse() {
            Ok(ts) => ts,
            Err(e) => return syn::Error::new_spanned(p, e).to_compile_error().into(),
        },
        None => quote! { crate },
    };
    let record = quote!(#krate::server::record);
    let written: Vec<String> = item
        .items
        .iter()
        .filter_map(|it| match it {
            syn::ImplItem::Fn(f) => Some(f.sig.ident.to_string()),
            _ => None,
        })
        .collect();
    let methods = [
        (
            "get_field",
            quote! {
                fn get_field(&self, name: &str) -> Option<#krate::types::EpicsValue> {
                    #record::RecordFields::get_member(self, name)
                }
            },
        ),
        (
            "put_field",
            quote! {
                fn put_field(
                    &mut self,
                    name: &str,
                    value: #krate::types::EpicsValue,
                ) -> #krate::error::CaResult<()> {
                    #record::RecordFields::put_member(self, name, value)
                }
            },
        ),
        (
            "link_text_ref",
            quote! {
                fn link_text_ref(&self, link_field: &str) -> Option<&[u8]> {
                    #record::RecordFields::member_link_text(self, link_field)
                }
            },
        ),
        (
            "simm_cells",
            quote! {
                fn simm_cells(&self) -> Option<#record::SimmCells> {
                    #record::RecordFields::member_simm_cells(self)
                }
            },
        ),
        (
            "cycle_cell",
            quote! {
                fn cycle_cell(&self, cell: #record::CycleCell) -> #record::CycleRead {
                    #record::RecordFields::member_cycle_cell(self, cell)
                }
            },
        ),
    ];
    for (name, method) in methods {
        if !written.iter().any(|w| w == name) {
            item.items.push(syn::parse_quote!(#method));
        }
    }
    quote!(#item).into()
}

struct RecordAttrs {
    record_type: String,
    crate_path: Option<String>,
    /// `#[record(constant_init = "SELL:SELN,DOL0:DO0")]` — the record's C
    /// `recGblInitConstantLink` table, as `LINK:TARGET` pairs. Emitted as
    /// `Record::constant_init_links`, which the init-seed owner
    /// (`PvDatabase::rec_gbl_init_constant_links`) applies; a record whose
    /// `Record` impl is hand-written declares the same table by overriding that
    /// method directly.
    constant_init: Vec<(String, String)>,
    /// `#[record(link_read_as(SELL = UShort))]` — the `dbrType` the record's C
    /// `dbGetLink` asks for each named link. Emitted as
    /// `Record::input_link_request`; the variant path is resolved by rustc.
    link_read_as: Vec<(String, syn::Ident)>,
    /// `#[record(init = some_fn)]` — the record's C `init_record`. The derive
    /// emits no `init_record` by default (the trait's no-op applies); a record
    /// type whose C `init_record` does real work (e.g. `seq`'s
    /// `prec->oldn = prec->seln`) names a free function `fn(&mut Self, u8) ->
    /// CaResult<()>` here, and the derive emits `Record::init_record`
    /// delegating to it. Kept a free function, not an inherent method, so the
    /// derive need not assume a method exists.
    init: Option<syn::Path>,
    /// `#[record(metadata_override = some_fn)]` — the record type's C rset
    /// lists fields its `get_control_double` / `get_graphic_double` /
    /// `get_units` / `get_precision` answers itself, beyond what the
    /// framework's per-field routing derives. Point this at a free function
    /// `fn(&Self, &str) -> Option<FieldMetadataOverride>` and the derive emits
    /// `Record::field_metadata_override` delegating to it. Same shape as
    /// [`RecordAttrs::init`]: a free function, so the derive need not assume an
    /// inherent method exists.
    metadata_override: Option<syn::Path>,
    /// `#[record(link_metadata_field = some_fn)]` — the record type's C rset
    /// answers some fields' `get_units` / `get_precision` /
    /// `get_graphic_double` / `get_alarm_double` from one of the record's own
    /// LINK fields rather than from the record (C's `get_linkNumber` /
    /// `get_dol` shape). Point this at a free function
    /// `fn(&Self, &str) -> Option<String>` returning the backing link field's
    /// name, and the derive emits `Record::link_backed_metadata_field`
    /// delegating to it. Same free-function shape as
    /// [`RecordAttrs::metadata_override`].
    link_metadata_field: Option<syn::Path>,
    /// `#[record(monitor = some_fn)]` — the record's C `monitor()`.
    monitor: Option<syn::Path>,
    /// `#[record(take_cycle_posted_fields = some_fn)]`.
    take_cycle_posted_fields: Option<syn::Path>,
    /// `#[record(dset_owns_udf_on_computed)]` — the record's C `process()` does
    /// NOT re-derive `udf` after a device read that wrote VAL directly (C
    /// `return 2`), because the `else if (status == 2) status = 0;` fold sits
    /// AFTER the UDF assignment (`biRecord.c:136-141`) or is absent entirely
    /// (`longinRecord.c:148`, `int64inRecord.c:144`). Emitted as
    /// `Record::rederives_udf_on_computed_read` → `false`. Default `false` (the
    /// trait default `true` applies), which is `aiRecord.c:158-161`'s shape and
    /// the majority.
    dset_owns_udf_on_computed: bool,
    /// `#[record(seeds_trackers)]` — the record's C `init_record` seeds
    /// MLST/ALST/LALM from VAL past its dset init's status return.
    seeds_trackers: bool,
    /// `#[record(soft_input_read_as = Long)]` — the `LinkReadAs` variant every
    /// soft dset of the record type reads INP at (`devLiSoft` and
    /// `devLiSoftCallback` both ask `DBR_LONG`). Emitted as
    /// `Record::soft_input_request`; the variant path is resolved by rustc, so
    /// a misspelt one is a compile error.
    soft_input_read_as: Option<syn::Ident>,
    /// `#[record(process_status = SOME_RULE)]`.
    process_status: Option<syn::Path>,
    /// `#[record(stamp_point = AfterLinkWrites)]` — a `StampPoint` variant.
    stamp_point: Option<syn::Ident>,
    /// `#[record(spill(INP, HIHI, ...))]` — the declared fields the record
    /// keeps no member for, which the framework stores. Given, the derive
    /// emits `slot_map!`'s sectioned form, so every declared field must be a
    /// `#[field]` or named here.
    spill: Option<Vec<syn::Ident>>,
}

struct FieldInfo {
    ident: syn::Ident,
    epics_name: String,
    ty: syn::Type,
    read_only: bool,
    /// `#[field(accept(Long, ...))]`: carriers `put` takes beyond its class's,
    /// cast with `as`.
    accept: Vec<syn::Ident>,
    /// `#[field(hand)]`: a member its class does not store; its `get` hook
    /// serves it, and its `put` hook stores it or it takes no put.
    hand: bool,
    /// `#[field(get = path)]`: the `fn(&Self) -> Option<EpicsValue>` that
    /// serves the field in its class's place.
    get: Option<syn::Path>,
    /// `#[field(put = path)]`: the `fn(&mut Self, &'static str, EpicsValue)
    /// -> CaResult<()>` that stores a put of the field in its class's place.
    put: Option<syn::Path>,
}

fn impl_epics_record(input: &DeriveInput) -> syn::Result<proc_macro2::TokenStream> {
    let name = &input.ident;
    let attrs = parse_record_attrs(input)?;
    let record_type_str = &attrs.record_type;

    // Determine crate path
    let krate: proc_macro2::TokenStream = match &attrs.crate_path {
        Some(p) => p.parse().unwrap(),
        None => quote! { crate },
    };

    // Parse fields
    let fields = match &input.data {
        Data::Struct(data) => match &data.fields {
            Fields::Named(fields) => fields,
            _ => {
                return Err(syn::Error::new_spanned(
                    input,
                    "EpicsRecord requires named fields",
                ));
            }
        },
        _ => {
            return Err(syn::Error::new_spanned(
                input,
                "EpicsRecord can only be derived for structs",
            ));
        }
    };

    let field_infos = parse_members(fields, false)?;

    // NOTE: the derive deliberately emits NO field declaration. A record type
    // is declared by its `.dbd` and by nothing else; the generated table in
    // `dbd_generated` is what `FieldDeclaration::field_list` serves. Deriving
    // the declaration from the Rust struct member instead is what typed
    // `longin.ADEL` `DBF_DOUBLE` (the member is an `f64`) where
    // `longinRecord.dbd` says `DBF_LONG`, and typed every `DBF_MENU` field as
    // a bare integer with no `menu()`. The member types the *storage*; only the
    // `.dbd` types the *field*.

    let record = quote!(#krate::server::record);
    let rtype = proc_macro2::Ident::new(record_type_str, proc_macro2::Span::call_site());
    let slots = quote!(#record::dbd_generated::slots::#rtype);
    let members = Members {
        record: record.clone(),
        slots: slots.clone(),
        fields: &field_infos,
    };
    let konst = field_const;
    let store = |fi: &FieldInfo, method: &str, args: proc_macro2::TokenStream| {
        members.store(fi, method, args)
    };

    let get_arms = members.get_arms();

    // A `read_only` member is stored like any other: `SPC_NOMOD` is refused
    // to a client by the database's `check_no_mod_in_db_put` alone.
    let put_arms: Vec<_> = field_infos
        .iter()
        .map(|fi| {
            let (epics_name, ident) = (&fi.epics_name, &fi.ident);
            let put = store(fi, "put", quote!(&mut self.#ident, value, #epics_name));
            (epics_name.clone(), quote!(#put?))
        })
        .collect();

    // `slot_ref`/`slot_mut` at `slots::<record_type>`, each member's class
    // deciding whether it is a slot value. A read-only member gets a
    // `slot_mut` only when the record answers `declared_store`, which the
    // load path stores through.
    let slot_arms = |method: &str, rw: bool| -> Vec<_> {
        field_infos
            .iter()
            .filter(|fi| !rw || !fi.read_only || attrs.spill.is_some())
            .map(|fi| {
                let (konst, ident) = (konst(fi), &fi.ident);
                let member = if rw {
                    quote!(&mut self.#ident)
                } else {
                    quote!(&self.#ident)
                };
                let slot = store(fi, method, member);
                quote! { __slots::#konst => #slot, }
            })
            .collect()
    };
    let (ref_arms, mut_arms) = (slot_arms("slot_ref", false), slot_arms("slot_mut", true));
    let slot_ref_method = if ref_arms.is_empty() {
        quote! {}
    } else {
        quote! {
            fn slot_ref(&self, slot: #record::FieldSlot) -> Option<#record::SlotRef<'_>> {
                use #slots as __slots;
                match slot {
                    #(#ref_arms)*
                    _ => None,
                }
            }
        }
    };
    let slot_mut_method = if mut_arms.is_empty() {
        quote! {}
    } else {
        quote! {
            fn slot_mut(&mut self, slot: #record::FieldSlot) -> Option<#record::SlotMut<'_>> {
                use #slots as __slots;
                match slot {
                    #(#mut_arms)*
                    _ => None,
                }
            }
        }
    };
    let declared_store_method = match &attrs.spill {
        Some(spill) => {
            let members: Vec<_> = field_infos.iter().map(konst).collect();
            let stores = field_infos.iter().map(|fi| {
                let (konst, ident) = (konst(fi), &fi.ident);
                let declared = store(fi, "declared_store", quote!(&self.#ident));
                quote! { __slots::#konst => #declared, }
            });
            quote! {
                fn declared_store(
                    &self,
                    slot: #record::FieldSlot,
                ) -> Option<#record::DeclaredStore> {
                    use #slots as __slots;
                    const _: () = assert!(
                        #record::covers_every_slot::<{ __slots::COUNT }>(&[
                            #(__slots::#members,)* #(__slots::#spill,)*
                        ]),
                        "the members and spill() do not name every declared field exactly once"
                    );
                    Some(match slot {
                        #(#stores)*
                        #(__slots::#spill => #record::DeclaredStore::Spill,)*
                        _ => return None,
                    })
                }
            }
        }
        None => quote! {},
    };

    // `Record::link_text_ref`: a member whose class is a link lends its text.
    let link_text_method = if field_infos.is_empty() {
        quote! {}
    } else {
        let link_text = name_match(&ident("link_field"), members.link_text_arms(), quote!(None));
        quote! {
            fn link_text_ref(&self, link_field: &str) -> Option<&[u8]> {
                #link_text
            }
        }
    };

    // SIMM/SIMS/SDLY — emit `Record::simm_cells`.
    let simm_cells_method = match members.simm_cells(input, "EpicsRecord")? {
        Some(cells) => quote! {
            fn simm_cells(&self) -> Option<#krate::server::record::SimmCells> {
                #cells
            }
        },
        None => quote! {},
    };

    // DLY0..DLYF and DO0..DOF — emit `Record::seq_group_cells`, keyed on the
    // member names like `simm_cells`; all thirty-two or none.
    let cell = |name: &str| members.cell(name);
    const GROUPS: &str = "0123456789ABCDEF";
    let group_cells: Vec<_> = GROUPS
        .chars()
        .map(|g| (cell(&format!("DLY{g}")), cell(&format!("DO{g}"))))
        .collect();
    let seq_group_cells_method = if group_cells.iter().all(|c| matches!(c, (None, None))) {
        quote! {}
    } else if group_cells.iter().all(|c| matches!(c, (Some(_), Some(_)))) {
        let arms = group_cells.iter().enumerate().map(|(i, (dly, dov))| {
            let (dly, dov) = (&dly.unwrap().ident, &dov.unwrap().ident);
            quote! { #i => Some((self.#dly, self.#dov)), }
        });
        quote! {
            fn seq_group_cells(&self, group: usize) -> Option<(f64, f64)> {
                match group {
                    #(#arms)*
                    _ => None,
                }
            }
        }
    } else {
        return Err(syn::Error::new_spanned(
            input,
            "EpicsRecord: a record carrying any of DLY0..DLYF/DO0..DOF must carry all \
             thirty-two (they back `Record::seq_group_cells`)",
        ));
    };

    // `#[record(constant_init = "LINK:TARGET,...")]` — the record's C
    // `recGblInitConstantLink` table. Omitted entirely when the record declares
    // none, so the trait default (no constant seeds) applies.
    let constant_init_method = if attrs.constant_init.is_empty() {
        quote! {}
    } else {
        let seeds: Vec<_> = attrs
            .constant_init
            .iter()
            .map(|(link, target)| {
                quote! {
                    #krate::server::record::ConstantInitLink::new(#link, #target)
                }
            })
            .collect();
        quote! {
            fn constant_init_links(&self) -> Vec<#krate::server::record::ConstantInitLink> {
                vec![#(#seeds),*]
            }
        }
    };

    // `#[record(link_read_as(LINK = Variant, ...))]` — emit
    // `Record::input_link_request`. Omitted when none is declared, so the
    // trait default (`Native` for every link) applies.
    let link_request_method = if attrs.link_read_as.is_empty() {
        quote! {}
    } else {
        let links = attrs.link_read_as.iter().map(|(link, _)| link);
        let variants = attrs.link_read_as.iter().map(|(_, variant)| variant);
        quote! {
            fn input_link_request(
                &self,
                link_field: &str,
            ) -> #krate::server::record::InputLinkRequest {
                #krate::server::record::InputLinkRequest::As(match link_field {
                    #(#links => #krate::server::record::LinkReadAs::#variants,)*
                    _ => #krate::server::record::LinkReadAs::Native,
                })
            }
        }
    };

    // `#[record(init = some_fn)]` — emit `Record::init_record` delegating to
    // the named free function. Omitted entirely when the record declares no
    // init, so the trait default (no-op) applies.
    let init_method = match &attrs.init {
        Some(path) => quote! {
            fn init_record(&mut self, pass: u8) -> #krate::error::CaResult<()> {
                #path(self, pass)
            }
        },
        None => quote! {},
    };

    // `#[record(metadata_override = some_fn)]` — emit
    // `Record::field_metadata_override` delegating to the named free function.
    // Omitted entirely when the record declares none, so the trait default
    // (`None` — the framework's routing owns every field) applies.
    let metadata_override_method = match &attrs.metadata_override {
        Some(path) => quote! {
            fn field_metadata_override(
                &self,
                field: &str,
            ) -> Option<#krate::server::record::FieldMetadataOverride> {
                #path(self, field)
            }
        },
        None => quote! {},
    };

    // `#[record(link_metadata_field = some_fn)]` — emit
    // `Record::link_backed_metadata_field` delegating to the named free
    // function. Omitted entirely when the record declares none, so the trait
    // default (`None` — no field's metadata comes from a link) applies.
    let link_metadata_field_method = match &attrs.link_metadata_field {
        Some(path) => quote! {
            fn link_backed_metadata_field(&self, field: &str) -> Option<String> {
                #path(self, field)
            }
        },
        None => quote! {},
    };

    // A type that posts from its own `monitor()` is taken every cycle; one
    // that does not keeps `NONE`, so the walk never asks it.
    let (take_cycle_posted_method, hooks) = match &attrs.take_cycle_posted_fields {
        Some(path) => (
            quote! {
                fn take_cycle_posted_fields(&mut self) -> #krate::server::record::CycleMarks {
                    #path(self)
                }
            },
            quote! { CYCLE_POSTED },
        ),
        None => (quote! {}, quote! { NONE }),
    };
    let monitor_method = match &attrs.monitor {
        Some(path) => quote! {
            fn monitor(&mut self, m: &mut #krate::server::record::Monitor<'_>) {
                #path(self, m)
            }
        },
        None => quote! {},
    };

    // `#[record(dset_owns_udf_on_computed)]` — emit
    // `Record::rederives_udf_on_computed_read` returning `false` for the five
    // records whose C `process()` leaves `udf` to the dset on a `return 2`.
    let computed_udf_method = if attrs.dset_owns_udf_on_computed {
        quote! {
            fn rederives_udf_on_computed_read(&self) -> bool {
                false
            }
        }
    } else {
        quote! {}
    };

    // `#[record(seeds_trackers)]` — emit the C `if (status) return status;`
    // seed (`longinRecord.c:114-120`, `int64inRecord.c:114-116`).
    let seed_trackers_method = if attrs.seeds_trackers {
        quote! {
            fn seed_deadband_tracking(
                &mut self,
                dset_init: #krate::server::device_support::DsetInit,
            ) {
                if dset_init != #krate::server::device_support::DsetInit::Failed {
                    #krate::server::record::seed_trackers_from_val(self);
                }
            }
        }
    } else {
        quote! {}
    };

    let process_status_method = match &attrs.process_status {
        Some(path) => quote! {
            fn process_status_rule(&self) -> #krate::server::record::ProcessStatusRule {
                #path
            }
        },
        None => quote! {},
    };

    let stamp_point_method = match &attrs.stamp_point {
        Some(variant) => quote! {
            fn stamp_point(&self) -> #krate::server::record::StampPoint {
                #krate::server::record::StampPoint::#variant
            }
        },
        None => quote! {},
    };

    // `#[record(soft_input_read_as = Variant)]` — emit
    // `Record::soft_input_request` answering that variant under every soft DTYP.
    let soft_input_request_method = match &attrs.soft_input_read_as {
        Some(variant) => quote! {
            fn soft_input_request(
                &self,
                _soft: #krate::server::device_support::SoftDtyp,
            ) -> #krate::server::record::InputLinkRequest {
                #krate::server::record::InputLinkRequest::As(
                    #krate::server::record::LinkReadAs::#variant,
                )
            }
        },
        None => quote! {},
    };

    // The scan cycle's cells — emit `Record::cycle_cell`/`put_cycle_cell`,
    // keyed on the member names so a struct that stores a cell cannot forget
    // to opt in and leave the cycle reading it by name. A cell is read in its
    // class's carrier, or by name for a class that is no number; a put in that
    // carrier stores the member as its `put_field` arm does, and any other
    // carrier goes to `put_field` itself.
    let cycle_cells = members.cycle_cells();
    let cycle_cell_methods = if cycle_cells.iter().all(|(_, m)| m.is_none()) {
        quote! {}
    } else {
        let mut get_arms = Vec::new();
        let mut put_arms = Vec::new();
        for (variant, member) in &cycle_cells {
            get_arms.push(match member {
                Some(fi) => {
                    let ident = &fi.ident;
                    let read = store(fi, "cycle_read", quote!(&self.#ident));
                    quote! { #record::CycleCell::#variant => #read, }
                }
                None => quote! { #record::CycleCell::#variant => #record::CycleRead::Absent, },
            });
            put_arms.push(match member {
                Some(fi) if !fi.read_only => {
                    let (epics_name, ident) = (&fi.epics_name, &fi.ident);
                    let from = store(fi, "from_cycle", quote!(&value));
                    quote! {
                        #record::CycleCell::#variant => match #from {
                            Some(v) => {
                                self.validate_put(#epics_name, &value.lend())?;
                                self.#ident = v;
                                self.on_put(#epics_name);
                                Ok(())
                            }
                            None => self.put_field(#epics_name, value.into()),
                        },
                    }
                }
                Some(fi) => {
                    let epics_name = &fi.epics_name;
                    quote! {
                        #record::CycleCell::#variant => self.put_field(#epics_name, value.into()),
                    }
                }
                None => {
                    let epics_name = variant.to_string().to_uppercase();
                    quote! {
                        #record::CycleCell::#variant => self.put_field(#epics_name, value.into()),
                    }
                }
            });
        }
        quote! {
            #[inline]
            fn cycle_cell(&self, cell: #record::CycleCell) -> #record::CycleRead {
                match cell {
                    #(#get_arms)*
                }
            }

            fn put_cycle_cell(
                &mut self,
                cell: #record::CycleCell,
                value: #record::CycleValue,
            ) -> #krate::error::CaResult<()> {
                match cell {
                    #(#put_arms)*
                }
            }
        }
    };

    // A soft reading in VAL's own carrier is the store `put_cycle_cell`
    // makes; one in any other is the trait's wrapped read.
    let soft_input_entry_method = match cell("VAL").filter(|fi| !fi.read_only) {
        Some(fi) => {
            let from = store(fi, "from_cycle", quote!(&reading));
            let entries = [
                ("soft_input_read_f64", "f64", "Double"),
                ("soft_input_read_i32", "i32", "Long"),
                ("soft_input_read_i64", "i64", "Int64"),
            ]
            .map(|(entry, ty, carrier)| {
                let entry = proc_macro2::Ident::new(entry, proc_macro2::Span::call_site());
                let ty = proc_macro2::Ident::new(ty, proc_macro2::Span::call_site());
                let carrier = proc_macro2::Ident::new(carrier, proc_macro2::Span::call_site());
                quote! {
                    fn #entry(
                        &mut self,
                        value: #ty,
                        dpvt: &mut #krate::server::device_support::Dpvt,
                    ) -> #krate::error::CaResult<()> {
                        let reading = #record::CycleValue::#carrier(value);
                        match #from {
                            Some(_) => self.put_cycle_cell(#record::CycleCell::Val, reading),
                            None => self.soft_input_read(
                                Some(#krate::types::EpicsValue::#carrier(value)),
                                dpvt,
                            ),
                        }
                    }
                }
            });
            quote! { #(#entries)* }
        }
        None => quote! {},
    };

    let get_field = members.lent_text(&krate, name_match(&ident("name"), get_arms, quote!(None)));
    let put_field = name_match(
        &ident("name"),
        put_arms,
        quote!(return Err(#krate::error::CaError::FieldNotFound(name.to_string()))),
    );

    let expanded = quote! {
        impl #krate::server::record::Record for #name {
            #soft_input_entry_method
            #constant_init_method
            #link_request_method
            #init_method
            #monitor_method
            #computed_udf_method
            #seed_trackers_method
            #soft_input_request_method
            #process_status_method
            #stamp_point_method
            #cycle_cell_methods
            #metadata_override_method
            #link_metadata_field_method
            #take_cycle_posted_method

            // The derive emits no `pre_process_actions`.
            fn acts_before_process(&self) -> bool {
                false
            }

            fn cycle_hooks(&self) -> #krate::server::record::CycleHooks {
                #krate::server::record::CycleHooks::#hooks
            }

            fn record_type(&self) -> &'static str {
                #record_type_str
            }

            // A device support that writes the C struct's members, as the
            // `dev*Stream.c` files do, reaches them by downcasting.
            fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
                Some(self)
            }

            fn get_field(&self, name: &str) -> Option<#krate::types::EpicsValue> {
                #get_field
            }

            fn put_field(&mut self, name: &str, value: #krate::types::EpicsValue) -> #krate::error::CaResult<()> {
                self.validate_put(name, &value)?;
                #put_field
                self.on_put(name);
                Ok(())
            }

            #link_text_method
            #simm_cells_method
            #seq_group_cells_method
            #slot_ref_method
            #slot_mut_method
            #declared_store_method
        }
    };

    Ok(expanded)
}

fn parse_record_attrs(input: &DeriveInput) -> syn::Result<RecordAttrs> {
    let mut record_type = None;
    let mut crate_path = None;
    let mut constant_init: Vec<(String, String)> = Vec::new();
    let mut link_read_as: Vec<(String, syn::Ident)> = Vec::new();
    let mut init: Option<syn::Path> = None;
    let mut metadata_override: Option<syn::Path> = None;
    let mut link_metadata_field: Option<syn::Path> = None;
    let mut monitor: Option<syn::Path> = None;
    let mut take_cycle_posted_fields: Option<syn::Path> = None;
    let mut dset_owns_udf_on_computed = false;
    let mut seeds_trackers = false;
    let mut soft_input_read_as: Option<syn::Ident> = None;
    let mut process_status: Option<syn::Path> = None;
    let mut stamp_point: Option<syn::Ident> = None;
    let mut spill: Option<Vec<syn::Ident>> = None;

    for attr in &input.attrs {
        if attr.path().is_ident("record") {
            attr.parse_nested_meta(|meta| {
                if meta.path.is_ident("type") {
                    let value = meta.value()?;
                    let lit: Lit = value.parse()?;
                    if let Lit::Str(s) = lit {
                        record_type = Some(s.value());
                    }
                    Ok(())
                } else if meta.path.is_ident("crate_path") {
                    let value = meta.value()?;
                    let lit: Lit = value.parse()?;
                    if let Lit::Str(s) = lit {
                        crate_path = Some(s.value());
                    }
                    Ok(())
                } else if meta.path.is_ident("constant_init") {
                    let value = meta.value()?;
                    let lit: Lit = value.parse()?;
                    if let Lit::Str(s) = lit {
                        for pair in s.value().split(',').filter(|p| !p.trim().is_empty()) {
                            let (link, target) = pair.trim().split_once(':').ok_or_else(|| {
                                meta.error("constant_init entries are `LINK:TARGET` pairs")
                            })?;
                            constant_init
                                .push((link.trim().to_string(), target.trim().to_string()));
                        }
                    }
                    Ok(())
                } else if meta.path.is_ident("link_read_as") {
                    meta.parse_nested_meta(|entry| {
                        let link = entry
                            .path
                            .get_ident()
                            .ok_or_else(|| {
                                entry.error("link_read_as entries are `LINK = Variant`")
                            })?
                            .to_string();
                        link_read_as.push((link, entry.value()?.parse()?));
                        Ok(())
                    })
                } else if meta.path.is_ident("init") {
                    init = Some(meta.value()?.parse()?);
                    Ok(())
                } else if meta.path.is_ident("metadata_override") {
                    metadata_override = Some(meta.value()?.parse()?);
                    Ok(())
                } else if meta.path.is_ident("link_metadata_field") {
                    link_metadata_field = Some(meta.value()?.parse()?);
                    Ok(())
                } else if meta.path.is_ident("monitor") {
                    monitor = Some(meta.value()?.parse()?);
                    Ok(())
                } else if meta.path.is_ident("take_cycle_posted_fields") {
                    take_cycle_posted_fields = Some(meta.value()?.parse()?);
                    Ok(())
                } else if meta.path.is_ident("dset_owns_udf_on_computed") {
                    // Bare flag.
                    dset_owns_udf_on_computed = true;
                    Ok(())
                } else if meta.path.is_ident("seeds_trackers") {
                    // Bare flag.
                    seeds_trackers = true;
                    Ok(())
                } else if meta.path.is_ident("soft_input_read_as") {
                    soft_input_read_as = Some(meta.value()?.parse()?);
                    Ok(())
                } else if meta.path.is_ident("process_status") {
                    process_status = Some(meta.value()?.parse()?);
                    Ok(())
                } else if meta.path.is_ident("stamp_point") {
                    stamp_point = Some(meta.value()?.parse()?);
                    Ok(())
                } else if meta.path.is_ident("spill") {
                    // `spill()` is the sectioned form for a type with nothing
                    // to spill, which `parse_nested_meta` refuses.
                    let names;
                    syn::parenthesized!(names in meta.input);
                    let names = names.parse_terminated(syn::Ident::parse, syn::Token![,])?;
                    spill.get_or_insert_with(Vec::new).extend(names);
                    Ok(())
                } else {
                    Err(meta.error(
                        "expected `type`, `crate_path`, `constant_init`, `link_read_as`, `init`, \
                         `metadata_override`, `link_metadata_field`, \
                         `monitor`, `take_cycle_posted_fields`, \
                         `dset_owns_udf_on_computed`, `seeds_trackers`, `soft_input_read_as`, \
                         `process_status`, `stamp_point` or `spill`",
                    ))
                }
            })?;
        }
    }

    let record_type = record_type
        .ok_or_else(|| syn::Error::new_spanned(input, "missing #[record(type = \"...\")]"))?;

    Ok(RecordAttrs {
        record_type,
        crate_path,
        constant_init,
        link_read_as,
        init,
        metadata_override,
        link_metadata_field,
        monitor,
        take_cycle_posted_fields,
        dset_owns_udf_on_computed,
        seeds_trackers,
        soft_input_read_as,
        process_status,
        stamp_point,
        spill,
    })
}

/// `tokens` with every span set to `span`.
fn respan(tokens: proc_macro2::TokenStream, span: proc_macro2::Span) -> proc_macro2::TokenStream {
    tokens
        .into_iter()
        .map(|mut tree| {
            if let proc_macro2::TokenTree::Group(g) = &tree {
                let mut group = proc_macro2::Group::new(g.delimiter(), respan(g.stream(), span));
                group.set_span(span);
                tree = group.into();
            }
            tree.set_span(span);
            tree
        })
        .collect()
}

/// Every member but a `#[state]` one, as a field. `#[field(read_only)]` is
/// `EpicsRecord`'s, `accept` and `hand` are `RecordFields`'; the `.dbd` gives
/// the field its type, link and menu, so nothing else is said here.
fn parse_members(fields: &syn::FieldsNamed, record_fields: bool) -> syn::Result<Vec<FieldInfo>> {
    let mut infos = Vec::new();
    for field in fields
        .named
        .iter()
        .filter(|f| !f.attrs.iter().any(|a| a.path().is_ident("state")))
    {
        let ident = field.ident.as_ref().unwrap().clone();
        let mut info = FieldInfo {
            epics_name: ident.unraw().to_string().to_uppercase(),
            ident,
            ty: field.ty.clone(),
            read_only: false,
            accept: Vec::new(),
            hand: false,
            get: None,
            put: None,
        };
        for attr in field.attrs.iter().filter(|a| a.path().is_ident("field")) {
            attr.parse_nested_meta(|meta| {
                if !record_fields && meta.path.is_ident("read_only") {
                    info.read_only = true;
                    Ok(())
                } else if record_fields && meta.path.is_ident("accept") {
                    meta.parse_nested_meta(|carrier| {
                        let variant = carrier
                            .path
                            .get_ident()
                            .ok_or_else(|| carrier.error("accept() names `EpicsValue` variants"))?;
                        info.accept.push(variant.clone());
                        Ok(())
                    })
                } else if record_fields && meta.path.is_ident("hand") {
                    info.hand = true;
                    Ok(())
                } else if record_fields && meta.path.is_ident("get") {
                    info.get = Some(meta.value()?.parse()?);
                    Ok(())
                } else if record_fields && meta.path.is_ident("put") {
                    info.put = Some(meta.value()?.parse()?);
                    Ok(())
                } else if record_fields {
                    Err(meta.error(
                        "expected `accept(...)`, `hand`, `get = path` or `put = path`: the record \
                         type's `.dbd` types the field",
                    ))
                } else {
                    Err(meta
                        .error("expected `read_only`: the record type's `.dbd` types the field"))
                }
            })?;
        }
        if let Some(put) = &info.put
            && !info.accept.is_empty()
        {
            return Err(syn::Error::new_spanned(
                put,
                "`put = path` stores the field itself: no `accept(...)` beside it",
            ));
        }
        // Its arm is the member's one dispatch: an `_else` arm for it would
        // be reached only after the generated lookup missed it.
        if info.hand && info.get.is_none() {
            return Err(syn::Error::new_spanned(
                &info.ident,
                "a `hand` member is served by its `get = path` hook",
            ));
        }
        infos.push(info);
    }
    Ok(infos)
}

/// The field constant of a member at `slots::<record_type>`.
fn field_const(fi: &FieldInfo) -> proc_macro2::Ident {
    proc_macro2::Ident::new(&fi.epics_name, fi.ident.span())
}

/// The accessors `EpicsRecord` and `RecordFields` build from a struct's
/// members, through each member's `FieldStore` impl.
fn ident(name: &str) -> proc_macro2::Ident {
    proc_macro2::Ident::new(name, proc_macro2::Span::call_site())
}

/// A field name and the expression its accessor arm evaluates.
type NameArm = (String, proc_macro2::TokenStream);

/// A multiply-shift hash of a length group's keys onto `1 << bits` slots,
/// none holding more than two keys.
struct PerfectHash {
    mul: u64,
    bits: u32,
}

impl PerfectHash {
    fn slot(&self, key: u64, width: usize) -> usize {
        if width == 8 {
            (key.wrapping_mul(self.mul) >> (64 - self.bits)) as usize
        } else {
            ((key as u32).wrapping_mul(self.mul as u32) >> (32 - self.bits)) as usize
        }
    }
}

/// The hash for a group of at least 16 keys, where a binary search would take
/// more compares than the hash and one jump; one key per slot in a table of
/// at most eight per key, else two per slot in the smallest table that holds
/// them.
fn perfect_hash(keyed: &[(u64, proc_macro2::TokenStream)], width: usize) -> Option<PerfectHash> {
    const MIN_KEYS: usize = 16;
    const TRIES: u64 = 1 << 14;
    if keyed.len() < MIN_KEYS {
        return None;
    }
    let base = keyed.len().next_power_of_two().trailing_zeros();
    let search = |bits: u32, load: u8| {
        // splitmix64, so the table is the same on every build.
        let mut state = 0u64;
        (0..TRIES).find_map(|_| {
            state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
            let mut z = state;
            z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
            let hash = PerfectHash {
                mul: (z ^ (z >> 31)) | 1,
                bits,
            };
            let mut count = vec![0u8; 1 << bits];
            let fits = keyed.iter().all(|(key, _)| {
                let n = &mut count[hash.slot(*key, width)];
                *n += 1;
                *n <= load
            });
            // Both end slots taken, the table spans every value the shift
            // leaves, so the jump needs no range check.
            (fits && count[0] > 0 && count[count.len() - 1] > 0).then_some(hash)
        })
    };
    (base + 1..=base + 3)
        .find_map(|bits| search(bits, 1))
        .or_else(|| (base..=base + 4).find_map(|bits| search(bits, 2)))
}

/// `match name { arms, _ => fallback }`, dispatched on the name's length and
/// then its bytes read as one integer, so an arm costs the same wherever it
/// sits; a string `match` compares the arms in order. A large length group is
/// hashed onto a jump table instead of searched. A name longer than eight
/// bytes is matched as a string. Every miss leaves the block to the one
/// `fallback`.
fn name_match(
    name: &proc_macro2::Ident,
    arms: Vec<NameArm>,
    fallback: proc_macro2::TokenStream,
) -> proc_macro2::TokenStream {
    let mut by_len: std::collections::BTreeMap<usize, Vec<NameArm>> = Default::default();
    for arm in arms {
        by_len.entry(arm.0.len()).or_default().push(arm);
    }
    let long = by_len.split_off(&9);
    let groups: Vec<_> = by_len
        .into_iter()
        .map(|(len, arms)| {
            let (ty, width) = match len {
                1 => (quote!(u8), 1),
                2 => (quote!(u16), 2),
                3 | 4 => (quote!(u32), 4),
                _ => (quote!(u64), 8),
            };
            let bytes: Vec<_> = (0..len).map(|i| ident(&format!("__c{i}"))).collect();
            let pad = (len..width).map(|_| quote!(0));
            let literal = |key: u64| match width {
                1 => proc_macro2::Literal::u8_suffixed(key as u8),
                2 => proc_macro2::Literal::u16_suffixed(key as u16),
                4 => proc_macro2::Literal::u32_suffixed(key as u32),
                _ => proc_macro2::Literal::u64_suffixed(key),
            };
            let keyed: Vec<_> = arms
                .into_iter()
                .map(|(field, expr)| {
                    let mut key = [0u8; 8];
                    key[..len].copy_from_slice(field.as_bytes());
                    (u64::from_le_bytes(key), expr)
                })
                .collect();
            let key = quote!(#ty::from_le_bytes([#(#bytes,)* #(#pad),*]));
            let hashed = (width > 1).then(|| perfect_hash(&keyed, width)).flatten();
            let Some(hash) = hashed else {
                let keyed = keyed.into_iter().map(|(key, expr)| {
                    let key = literal(key);
                    quote! { #key => break '__field #expr, }
                });
                return quote! {
                    [#(#bytes),*] => match #key {
                        #(#keyed)*
                        _ => {}
                    },
                };
            };
            let mut slots: Vec<Vec<proc_macro2::TokenStream>> = vec![Vec::new(); 1 << hash.bits];
            for (key, expr) in keyed {
                let lit = literal(key);
                slots[hash.slot(key, width)].push(quote! {
                    if __key == #lit {
                        break '__field #expr;
                    }
                });
            }
            let slots = slots.into_iter().enumerate().map(|(slot, tests)| {
                let slot = proc_macro2::Literal::usize_unsuffixed(slot);
                quote! { #slot => { #(#tests)* } }
            });
            let index = match width {
                8 => {
                    let (mul, shift) = (hash.mul, 64 - hash.bits);
                    quote!((__key.wrapping_mul(#mul) >> #shift) as usize)
                }
                4 => {
                    let (mul, shift) = (hash.mul as u32, 32 - hash.bits);
                    quote!((__key.wrapping_mul(#mul) >> #shift) as usize)
                }
                _ => {
                    let (mul, shift) = (hash.mul as u32, 32 - hash.bits);
                    quote!((u32::from(__key).wrapping_mul(#mul) >> #shift) as usize)
                }
            };
            quote! {
                [#(#bytes),*] => {
                    let __key = #key;
                    match #index {
                        #(#slots)*
                        _ => {}
                    }
                }
            }
        })
        .collect();
    let long = long.into_values().flatten().map(|(field, expr)| {
        quote! { #field => break '__field #expr, }
    });
    quote! {
        '__field: {
            match *#name.as_bytes() {
                #(#groups)*
                _ => match #name {
                    #(#long)*
                    _ => {}
                },
            }
            #fallback
        }
    }
}

struct Members<'a> {
    /// `<crate>::server::record`.
    record: proc_macro2::TokenStream,
    /// `slots::<record_type>`.
    slots: proc_macro2::TokenStream,
    fields: &'a [FieldInfo],
}

impl Members<'_> {
    /// A call of the member's `FieldStore` impl, by its field's class: a field
    /// the `.dbd` does not declare has no class, and a member type the class
    /// does not hold has no impl, so either fails at the member.
    fn store(
        &self,
        fi: &FieldInfo,
        method: &str,
        args: proc_macro2::TokenStream,
    ) -> proc_macro2::TokenStream {
        let (record, slots) = (&self.record, &self.slots);
        let (konst, ty, span) = (field_const(fi), &fi.ty, fi.ty.span());
        let method = proc_macro2::Ident::new(method, span);
        // Every token of the path at the member's type, so rustc reports an
        // unimplemented class there and not at the derive.
        let path = respan(
            quote!(<#slots::#konst as #record::store::FieldStore<#ty>>),
            span,
        );
        quote_spanned! {span=> #path::#method(#args) }
    }

    /// The members the accessors serve: every one but a `hand` one.
    fn served(&self) -> impl Iterator<Item = &FieldInfo> {
        self.fields.iter().filter(|fi| !fi.hand)
    }

    fn cell(&self, name: &str) -> Option<&FieldInfo> {
        self.fields.iter().find(|fi| fi.epics_name == name)
    }

    /// A member's `get` hook, or its class's `get`; a `hand` member has the
    /// hook.
    fn get_arms(&self) -> Vec<NameArm> {
        self.fields
            .iter()
            .map(|fi| {
                let ident = &fi.ident;
                if let Some(hook) = &fi.get {
                    return (fi.epics_name.clone(), quote!(#hook(self)));
                }
                let get = self.store(fi, "get", quote!(&self.#ident));
                let text = self.store(fi, "text", quote!(&self.#ident));
                (
                    fi.epics_name.clone(),
                    quote! {
                        match #text {
                            Some(text) => {
                                __lent = text;
                                break '__text;
                            }
                            None => Some(#get),
                        }
                    },
                )
            })
            .collect()
    }

    /// `get_field` of `by_name`, whose member arms lend `__lent` and break
    /// `'__text` when its class serves text: the copy is made here, once.
    fn lent_text(
        &self,
        krate: &proc_macro2::TokenStream,
        by_name: proc_macro2::TokenStream,
    ) -> proc_macro2::TokenStream {
        if self.fields.iter().all(|fi| fi.get.is_some()) {
            return by_name;
        }
        // Assigned in the arm, not broken out with: a `let` whose block
        // returns is clippy's `diverging_sub_expression`.
        quote! {
            let __lent: &[u8];
            '__text: {
                return #by_name;
            }
            Some(#krate::types::EpicsValue::String(#krate::types::PvString::from(__lent)))
        }
    }

    /// A member whose class is a link lends its text.
    fn link_text_arms(&self) -> Vec<NameArm> {
        self.served()
            .map(|fi| {
                let ident = &fi.ident;
                let text = self.store(fi, "link_text", quote!(&self.#ident));
                (fi.epics_name.clone(), text)
            })
            .collect()
    }

    /// `Some(SimmCells { .. })` from the SIMM/SIMS/SDLY members, keyed on the
    /// member names rather than a marker so a struct that carries the
    /// simulation cells cannot forget to opt in and fall back to the by-name
    /// path; `None` for a struct with none of them. A type whose `.dbd` has
    /// SIMM/SIMS but no SDLY (busy, swait) simulates with no delay, C's
    /// `sdly < 0`; any other partial set is rejected.
    fn simm_cells(
        &self,
        input: &DeriveInput,
        derive: &str,
    ) -> syn::Result<Option<proc_macro2::TokenStream>> {
        let record = &self.record;
        let cell = |name| self.cell(name).filter(|fi| !fi.hand);
        match (cell("SIMM"), cell("SIMS"), cell("SDLY")) {
            (None, None, None) => Ok(None),
            (Some(simm), Some(sims), Some(sdly)) => {
                let (simm, sims, sdly) = (&simm.ident, &sims.ident, &sdly.ident);
                Ok(Some(quote! {
                    Some(#record::SimmCells {
                        simm: self.#simm,
                        sims: self.#sims,
                        sdly: self.#sdly,
                    })
                }))
            }
            (Some(simm), Some(sims), None) => {
                let (simm, sims) = (&simm.ident, &sims.ident);
                Ok(Some(quote! {
                    Some(#record::SimmCells {
                        simm: self.#simm,
                        sims: self.#sims,
                        sdly: -1.0,
                    })
                }))
            }
            _ => Err(syn::Error::new_spanned(
                input,
                format!(
                    "{derive}: a record carrying SDLY or one of SIMM/SIMS must carry SIMM and \
                     SIMS (they back `Record::simm_cells`)"
                ),
            )),
        }
    }

    /// The scan cycle's cells, each with the member that stores it.
    fn cycle_cells(&self) -> Vec<(proc_macro2::Ident, Option<&FieldInfo>)> {
        [
            ("VAL", "Val"),
            ("OVAL", "Oval"),
            ("HYST", "Hyst"),
            ("LALM", "Lalm"),
            ("AFTC", "Aftc"),
            ("AFVL", "Afvl"),
        ]
        .into_iter()
        .map(|(epics_name, variant)| {
            let variant = proc_macro2::Ident::new(variant, proc_macro2::Span::call_site());
            (variant, self.cell(epics_name))
        })
        .collect()
    }
}

// ── PVA Typed NT + service framework ─────────────────────────────────

/// Resolve the path to `epics_pva_rs` crate. Mirrors
/// [`epics_base_path`] for the PVA macros below.
fn epics_pva_path() -> proc_macro2::TokenStream {
    if let Ok(found) = crate_name("epics-pva-rs") {
        match found {
            // As in `epics_base_path`: a doctest or a bin of the package sees
            // `crate` as its own root.
            FoundCrate::Itself => quote!(::epics_pva_rs),
            FoundCrate::Name(name) => {
                let ident = proc_macro2::Ident::new(&name, proc_macro2::Span::call_site());
                quote!(::#ident)
            }
        }
    } else if let Ok(found) = crate_name("epics-rs") {
        match found {
            FoundCrate::Itself => quote!(crate::pva),
            FoundCrate::Name(name) => {
                let ident = proc_macro2::Ident::new(&name, proc_macro2::Span::call_site());
                quote!(::#ident::pva)
            }
        }
    } else {
        quote!(::epics_pva_rs)
    }
}

/// The member an NTScalar carries for a `#[nt(meta)]` field of this name
/// (pvxs `NTScalar::build`, `nt.cpp`).
fn nt_scalar_member(field: &str) -> Option<&'static str> {
    Some(match field {
        "alarm" => "alarm",
        "timestamp" | "time_stamp" | "timeStamp" => "timeStamp",
        "display" => "display",
        "control" => "control",
        "value_alarm" | "valueAlarm" => "valueAlarm",
        _ => return None,
    })
}

/// A name pvxs accepts for a member (`type.cpp`, `name_validate`).
fn is_member_name(name: &str) -> bool {
    name.starts_with(|c: char| c.is_ascii_alphabetic() || c == '_')
        && name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
}

struct NtMeta {
    ident: syn::Ident,
    ty: syn::Type,
    member: String,
}

struct NtScalarFields {
    value: (syn::Ident, syn::Type),
    meta: Vec<NtMeta>,
}

impl NtScalarFields {
    fn parse(input: &DeriveInput) -> syn::Result<Self> {
        let name = &input.ident;
        let fields = match &input.data {
            Data::Struct(s) => match &s.fields {
                Fields::Named(named) => &named.named,
                _ => {
                    return Err(syn::Error::new_spanned(
                        name,
                        "NTScalar derive requires a struct with named fields",
                    ));
                }
            },
            _ => {
                return Err(syn::Error::new_spanned(
                    name,
                    "NTScalar derive only works on structs",
                ));
            }
        };

        let mut value = None;
        let mut meta: Vec<NtMeta> = Vec::new();
        for field in fields {
            let Some(ident) = field.ident.clone() else {
                continue;
            };
            let (tagged, rename) = nt_field_args(field)?;
            let field_name = ident.unraw().to_string();
            if field_name == "value" {
                if tagged || rename.is_some() {
                    return Err(syn::Error::new_spanned(
                        ident,
                        "NTScalar derive: `value` is the value itself and takes no #[nt(...)]",
                    ));
                }
                value = Some((ident, field.ty.clone()));
                continue;
            }
            if !tagged {
                return Err(syn::Error::new_spanned(
                    ident,
                    "NTScalar derive: only `value` and `#[nt(meta)]`-tagged fields allowed",
                ));
            }
            let member = match rename {
                Some(lit) if is_member_name(&lit.value()) => lit.value(),
                Some(lit) => {
                    return Err(syn::Error::new_spanned(
                        lit,
                        "NTScalar derive: a member name is [a-zA-Z_][a-zA-Z0-9_]*",
                    ));
                }
                None => match nt_scalar_member(&field_name) {
                    Some(member) => member.to_string(),
                    None => {
                        return Err(syn::Error::new_spanned(
                            ident,
                            format!(
                                "NTScalar derive: `{field_name}` names no NTScalar member; \
                                 `alarm`, `timestamp`, `display`, `control` and \
                                 `value_alarm` do. For another member give its name: \
                                 #[nt(meta, rename = \"...\")]"
                            ),
                        ));
                    }
                },
            };
            if member == "value" || meta.iter().any(|m| m.member == member) {
                return Err(syn::Error::new_spanned(
                    ident,
                    format!("NTScalar derive: two fields for the member `{member}`"),
                ));
            }
            meta.push(NtMeta {
                ident,
                ty: field.ty.clone(),
                member,
            });
        }
        match value {
            Some(value) => Ok(Self { value, meta }),
            None => Err(syn::Error::new_spanned(
                name,
                "NTScalar derive requires a `value` field",
            )),
        }
    }
}

/// `#[nt(meta)]` and `#[nt(rename = "...")]` of one field.
fn nt_field_args(field: &syn::Field) -> syn::Result<(bool, Option<syn::LitStr>)> {
    let mut meta = false;
    let mut rename: Option<syn::LitStr> = None;
    for attr in field.attrs.iter().filter(|a| a.path().is_ident("nt")) {
        attr.parse_nested_meta(|m| {
            if m.path.is_ident("meta") {
                meta = true;
            } else if m.path.is_ident("rename") {
                if rename.is_some() {
                    return Err(m.error("NTScalar derive: a field has one `rename`"));
                }
                rename = Some(m.value()?.parse()?);
            } else {
                return Err(m.error("#[nt(...)] takes `meta` and `rename = \"...\"`"));
            }
            Ok(())
        })?;
    }
    Ok((meta, rename))
}

/// `#[derive(NTScalar)]` — generate a `TypedNT` impl for the
/// annotated struct. The struct must have:
///
/// - exactly one field named `value` of a primitive type (`f64`,
///   `i32`, `String`, etc.) — encoded as the NTScalar `value` slot
/// - any number of additional fields, each tagged `#[nt(meta)]` and
///   encoded as its type's `TypedNT` impl (`Alarm`, `TimeStamp`, custom
///   meta structs).
///
/// A meta field goes out as the NTScalar member it is named after:
///
/// | field | member |
/// | --- | --- |
/// | `alarm` | `alarm` |
/// | `timestamp`, `time_stamp` | `timeStamp` |
/// | `display` | `display` |
/// | `control` | `control` |
/// | `value_alarm` | `valueAlarm` |
///
/// Any other name does not compile, unless
/// `#[nt(meta, rename = "...")]` gives the member's name.
///
/// The wrapper structure id is taken from the `value` type's own
/// `TypedNT` descriptor (`epics:nt/NTScalar:1.0`,
/// `epics:nt/NTScalarArray:1.0`, or `epics:nt/NTEnum:1.0`). The
/// mandatory metadata members for that id — `alarm` and `timeStamp`
/// (and `display` for NTEnum) — are always present in the generated
/// descriptor and value: the `#[nt(meta)]` field for that member
/// supplies its own type/value, otherwise a default is filled in.
/// A derived type therefore cannot claim a normative structure id while
/// omitting the members that id requires.
///
/// ```
/// use epics_pva_rs::nt::{Alarm, TimeStamp};
///
/// #[derive(epics_macros_rs::NTScalar)]
/// struct MotorPos {
///     value: f64,
///     #[nt(meta)] alarm: Alarm,
///     #[nt(meta)] timestamp: TimeStamp,
/// }
/// # use epics_pva_rs::{nt::{NTScalar, TypedNT}, pvdata::ScalarType};
/// # let standard = NTScalar::new(ScalarType::Double);
/// # assert_eq!(MotorPos::descriptor(), standard.build());
/// # MotorPos::from_pv_field(&standard.create()).unwrap();
/// ```
#[proc_macro_derive(NTScalar, attributes(nt))]
pub fn derive_nt_scalar(input: TokenStream) -> TokenStream {
    let input = parse_macro_input!(input as DeriveInput);
    let krate = epics_pva_path();
    let name = &input.ident;

    // The derive does not yet handle generic / lifetime params —
    // `descriptor()` would need to resolve every `T: TypedNT`
    // bound at expansion time, and the runtime helpers don't know
    // how to wrap a borrow. Reject up front with a clear message
    // instead of emitting code that fails with a confusing trait
    // resolution error 200 lines later.
    if !input.generics.params.is_empty() {
        return syn::Error::new_spanned(
            &input.generics,
            "NTScalar derive does not support generic or lifetime \
             parameters; implement TypedNT manually for parameterised types",
        )
        .to_compile_error()
        .into();
    }

    let NtScalarFields {
        value: (value_ident, value_ty),
        meta,
    } = match NtScalarFields::parse(&input) {
        Ok(fields) => fields,
        Err(e) => return e.to_compile_error().into(),
    };
    let meta_member_names: Vec<&String> = meta.iter().map(|m| &m.member).collect();
    let meta_field_idents: Vec<&syn::Ident> = meta.iter().map(|m| &m.ident).collect();
    let meta_field_tys: Vec<&syn::Type> = meta.iter().map(|m| &m.ty).collect();

    let value_ty_path = quote!(<#value_ty as #krate::nt::TypedNT>::descriptor());
    let value_to_field =
        quote!(<#value_ty as #krate::nt::TypedNT>::to_pv_field(&self.#value_ident));
    let value_from_field = quote! {
        <#value_ty as #krate::nt::TypedNT>::from_pv_field(__field)
            .map_err(|e| __rt::wrong_type("value", &e.to_string()))?
    };

    // Extract the inner `value` PvField from the parent wrapper
    // structure and pass it to the value type's TypedNT impl. The
    // primitive impls (and Vec<T>, EnumValue, ...) all expect to
    // see their full-wrapper shape (e.g. `epics:nt/NTScalar:1.0` for
    // f64, `epics:nt/NTScalarArray:1.0` for Vec<f64>), so we
    // re-wrap the raw `value` field in the inner type's expected
    // wrapper before forwarding.
    let value_extract = quote! {
        {
            let raw = __s
                .get_field("value")
                .ok_or_else(|| __rt::missing("value"))?;
            let __wrap_sid = match #value_ty_path {
                __rt::FieldDesc::Structure { struct_id, .. } => struct_id,
                _ => "epics:nt/NTScalar:1.0".to_string(),
            };
            let mut __wrap = __rt::PvStructure::new(&__wrap_sid);
            __wrap
                .fields
                .push(("value".into(), raw.clone()));
            let __field = __rt::PvField::Structure(__wrap);
            let __field = &__field;
            #value_from_field
        }
    };

    let expanded = quote! {
        impl #krate::nt::TypedNT for #name {
            fn descriptor() -> #krate::pvdata::FieldDesc {
                use #krate::nt::typed::__rt;
                let mut __fields: ::std::vec::Vec<(::std::string::String, __rt::FieldDesc)> =
                    ::std::vec::Vec::new();
                // The `value` slot's wire type is taken from the
                // user's `value` field type's TypedNT::descriptor —
                // that descriptor is itself an NTScalar wrapper, so
                // we pull out its `value` field. Falling back to
                // Variant when the wrapper looks unexpected keeps
                // user-defined nested NT compositions working.
                // I-2: derive the wrapper struct_id from the inner
                // value type's descriptor so the same derive macro
                // covers NTScalar / NTScalarArray / NTEnum.
                let __inner = #value_ty_path;
                let (__sid, __value_field) = match __inner {
                    __rt::FieldDesc::Structure { struct_id, fields } => {
                        let __value_field = fields.into_iter()
                            .find(|(n, _)| n == "value")
                            .map(|(_, f)| f)
                            .unwrap_or(__rt::FieldDesc::Variant);
                        (struct_id, __value_field)
                    }
                    other => ("epics:nt/NTScalar:1.0".to_string(), other),
                };
                __fields.push(("value".into(), __value_field));
                #(
                    __fields.push((
                        #meta_member_names.into(),
                        <#meta_field_tys as #krate::nt::TypedNT>::descriptor(),
                    ));
                )*
                // Guarantee the mandatory NT metadata members for the
                // resolved structure ID are present (alarm/timeStamp, plus
                // display for NTEnum) even when the user declared none —
                // pvxs `NTScalar`/`NTEnum::build()` always emit them
                // (nt.cpp:44-53, :121-131), so a type claiming the ID must.
                let __fields = __rt::ensure_nt_meta_desc(&__sid, __fields);
                __rt::FieldDesc::Structure {
                    struct_id: __sid,
                    fields: __fields.into(),
                }
            }

            fn to_pv_field(&self) -> #krate::pvdata::PvField {
                use #krate::nt::typed::__rt;
                let __sid = match #value_ty_path {
                    __rt::FieldDesc::Structure { struct_id, .. } => struct_id,
                    _ => "epics:nt/NTScalar:1.0".to_string(),
                };
                let mut __s = __rt::PvStructure::new(&__sid);
                // Inner TypedNT impl may return either a bare scalar
                // or an NTScalar wrapper struct. Unwrap to grab the
                // `value` slot so the parent struct stays
                // single-level.
                let __inner_field = #value_to_field;
                let __value_slot = match __inner_field {
                    __rt::PvField::Structure(inner) => {
                        inner.fields
                            .into_iter()
                            .find(|(n, _)| n == "value")
                            .map(|(_, f)| f)
                            .unwrap_or(__rt::PvField::Scalar(__rt::ScalarValue::Int(0)))
                    }
                    other => other,
                };
                __s.fields.push(("value".into(), __value_slot));
                #(
                    __s.fields.push((
                        #meta_member_names.into(),
                        <#meta_field_tys as #krate::nt::TypedNT>::to_pv_field(&self.#meta_field_idents),
                    ));
                )*
                // Mirror descriptor(): fill any mandatory NT metadata member
                // the user omitted with its default so the value matches the
                // advertised normative structure ID.
                __s.fields = __rt::ensure_nt_meta_value(&__sid, __s.fields);
                __rt::PvField::Structure(__s)
            }

            fn from_pv_field(
                __field: &#krate::pvdata::PvField,
            ) -> ::std::result::Result<Self, #krate::nt::TypedNTError> {
                use #krate::nt::typed::__rt;
                let __s = match __field {
                    __rt::PvField::Structure(s) => s,
                    _ => return Err(__rt::wrong_type("<root>", "expected NTScalar wrapper")),
                };
                // I-2: accept any wrapper id, including
                // NTScalar / NTScalarArray / NTEnum / empty,
                // since the derive emits whatever the value's
                // TypedNT impl declared. Concrete shape mismatch
                // surfaces inside `from_pv_field` for the value
                // type via WrongType.
                let __expected_sid = match #value_ty_path {
                    __rt::FieldDesc::Structure { struct_id, .. } => struct_id,
                    _ => "epics:nt/NTScalar:1.0".to_string(),
                };
                if !(__s.struct_id.is_empty() || __s.struct_id == __expected_sid) {
                    return Err(__rt::wrong_struct_id(&__expected_sid, &__s.struct_id));
                }
                let __value: #value_ty = #value_extract;
                #(
                    let #meta_field_idents: #meta_field_tys = {
                        let raw = __s
                            .get_field(#meta_member_names)
                            .ok_or_else(|| __rt::missing(#meta_member_names))?;
                        <#meta_field_tys as #krate::nt::TypedNT>::from_pv_field(raw)?
                    };
                )*
                Ok(Self {
                    #value_ident: __value,
                    #( #meta_field_idents, )*
                })
            }
        }
    };

    expanded.into()
}

/// `#[pva_service]` — turn an `impl Block` for a service struct
/// into a `PvaService` (in `epics_pva_rs::service`). Every async
/// method becomes a wire-callable RPC; positional parameters are
/// extracted from the request struct's named fields.
///
/// Return-value contract:
/// - a method returning `Result<T, E>` (`T: IntoServiceResponse`,
///   `E: Display`) is the idiomatic form: `Ok(T)` is encoded as the
///   success response, and `Err(e)` becomes an **RPC operation error**
///   (wire `Status::error`), so the client's call resolves to an error
///   — matching pvxs `op->error(...)` (`sharedpv.cpp:162-180`,
///   `test/testrpc.cpp:193-209`). An app that wants an explicit
///   non-error status payload returns `Ok(Status::error(...))`.
/// - a method returning a plain `T: IntoServiceResponse` is always a
///   success response.
///
/// The `Result` vs non-`Result` decision is made by the type system via
/// `IntoServiceOutcome`, not by inspecting how the return type is
/// spelled, so a return type that is a *type alias* for `Result`
/// (`type RpcResult<T> = Result<T, String>`, `anyhow::Result<T>`, …)
/// routes its `Err` to the operation-error path just like a literal
/// `Result`.
///
/// Restrictions:
/// - methods must be `&self` async
/// - parameters must implement `ServiceArg`
/// - the success type must implement `IntoServiceResponse`
///
/// ```ignore
/// struct MotorService { driver: Arc<Driver> }
///
/// #[epics_macros_rs::pva_service]
/// impl MotorService {
///     async fn r#move(&self, target: f64, velocity: f64) -> Result<f64, String> {
///         self.driver.start(target, velocity).await
///     }
/// }
/// ```
#[proc_macro_attribute]
pub fn pva_service(_attr: TokenStream, item: TokenStream) -> TokenStream {
    let krate = epics_pva_path();
    let input = parse_macro_input!(item as syn::ItemImpl);
    let self_ty = &input.self_ty;

    let mut method_arms = Vec::new();
    for item in &input.items {
        let syn::ImplItem::Fn(m) = item else {
            continue;
        };
        // Only async fn(&self, ...) methods are exposed.
        if m.sig.asyncness.is_none() {
            continue;
        }
        let mut iter = m.sig.inputs.iter();
        match iter.next() {
            Some(syn::FnArg::Receiver(_)) => {}
            _ => continue, // skip non-method functions
        }
        let method_name = m.sig.ident.unraw().to_string();
        let method_ident = &m.sig.ident;

        let mut arg_names: Vec<String> = Vec::new();
        let mut arg_idents: Vec<syn::Ident> = Vec::new();
        let mut arg_tys: Vec<syn::Type> = Vec::new();
        for arg in iter {
            let syn::FnArg::Typed(pat_ty) = arg else {
                continue;
            };
            let syn::Pat::Ident(pat_ident) = &*pat_ty.pat else {
                continue;
            };
            arg_names.push(pat_ident.ident.unraw().to_string());
            arg_idents.push(pat_ident.ident.clone());
            arg_tys.push((*pat_ty.ty).clone());
        }

        // The return value's dispatch outcome is decided by the type
        // system, not by syntactically testing whether the return type
        // spells `Result`: `IntoServiceOutcome` has a blanket impl for
        // `T: IntoServiceResponse` (always a success response) and a
        // `Result<T, E>` impl that routes `Err` to the RPC
        // operation-error path (`ServiceError::Method` → wire
        // `Status::error`, pvxs `op->error`). A proc-macro cannot resolve
        // a return type that is a *type alias* for `Result` (e.g.
        // `RpcResult<T>` / `anyhow::Result<T>`), but the compiler resolves
        // it before selecting the impl, so an aliased `Result` behaves
        // identically to a literal one. The `Result` arm never lives in an
        // `IntoServiceResponse for Result` impl, so an `Err` can never be
        // silently encoded as a success NTRPCStatus payload.
        let return_handling = quote! {
            #krate::service::types::IntoServiceOutcome::into_service_outcome(__out)
        };

        let dispatch_arm = quote! {
            {
                let __svc: ::std::sync::Arc<#self_ty> = self.clone();
                #krate::service::ServiceMethod {
                    name: #method_name.into(),
                    dispatch: ::std::sync::Arc::new(move |__req: #krate::pvdata::PvField| {
                        let __svc = __svc.clone();
                        ::std::boxed::Box::pin(async move {
                            let __args = #krate::service::Args::from_pv_field(&__req);
                            #(
                                let #arg_idents: #arg_tys = __args
                                    .get_named::<#arg_tys>(#arg_names)?;
                            )*
                            let __out = __svc.#method_ident(#( #arg_idents ),*).await;
                            #return_handling
                        })
                    }),
                }
            }
        };
        method_arms.push(dispatch_arm);
    }

    let impl_block = &input;
    let expanded = quote! {
        #impl_block

        impl #krate::service::PvaService for #self_ty {
            fn methods(self: ::std::sync::Arc<Self>) -> ::std::vec::Vec<#krate::service::ServiceMethod> {
                ::std::vec![ #( #method_arms ),* ]
            }
        }
    };
    expanded.into()
}

/// `#[derive(NTTable)]` — generate a `TypedNT` impl for a
/// table-shaped struct. Every field of the annotated struct must
/// be a `Vec<T>` where `T: TypedNT` (the column type), or it does
/// not compile. Field names become column labels as they are.
///
/// Wire shape:
/// ```text
/// epics:nt/NTTable:1.0 {
///     labels: Vec<String>,    // column names (declared field order)
///     value: {                // one Vec<T> per column
///         col1: Vec<T1>,
///         col2: Vec<T2>,
///         ...
///     },
///     descriptor: String,     // normative NTTable metadata, always
///     alarm: alarm_t,         // emitted (pvxs NTTable::build, nt.cpp)
///     timeStamp: time_t,
/// }
/// ```
///
/// ```
/// use epics_pva_rs::nt::derive::NTTable;
///
/// #[derive(NTTable)]
/// struct ScanResult {
///     timestamp: Vec<f64>,
///     position:  Vec<f64>,
///     intensity: Vec<f64>,
/// }
/// ```
///
/// `alarm` and `timeStamp` are not columns and cannot be given:
///
/// ```compile_fail,E0277
/// # use epics_pva_rs::nt::{Alarm, derive::NTTable};
/// #[derive(NTTable)]
/// struct ScanResult {
///     position: Vec<f64>,
///     alarm: Alarm,
/// }
/// ```
#[proc_macro_derive(NTTable)]
pub fn derive_nt_table(input: TokenStream) -> TokenStream {
    let input = parse_macro_input!(input as DeriveInput);
    let krate = epics_pva_path();
    let name = &input.ident;

    if !input.generics.params.is_empty() {
        return syn::Error::new_spanned(
            &input.generics,
            "NTTable derive does not support generic or lifetime parameters; \
             implement TypedNT manually for parameterised tables",
        )
        .to_compile_error()
        .into();
    }

    let fields = match &input.data {
        Data::Struct(s) => match &s.fields {
            Fields::Named(named) => &named.named,
            _ => {
                return syn::Error::new_spanned(
                    name,
                    "NTTable derive requires a struct with named fields",
                )
                .to_compile_error()
                .into();
            }
        },
        _ => {
            return syn::Error::new_spanned(name, "NTTable derive only works on structs")
                .to_compile_error()
                .into();
        }
    };

    let mut col_idents: Vec<syn::Ident> = Vec::new();
    let mut col_tys: Vec<syn::Type> = Vec::new();
    for field in fields {
        let Some(ident) = field.ident.clone() else {
            continue;
        };
        col_idents.push(ident);
        col_tys.push(field.ty.clone());
    }
    let col_names: Vec<String> = col_idents.iter().map(|i| i.unraw().to_string()).collect();

    if col_idents.is_empty() {
        return syn::Error::new_spanned(name, "NTTable derive requires at least one column field")
            .to_compile_error()
            .into();
    }

    // Each column is encoded as Vec<T>; we extract the wire-format
    // descriptor's `value` slot from <Vec<T> as TypedNT>::descriptor()
    // and wrap into the inner `value` struct of NTTable.
    let expanded = quote! {
        impl #krate::nt::TypedNT for #name {
            fn descriptor() -> #krate::pvdata::FieldDesc {
                use #krate::nt::typed::__rt;
                let mut __value_fields: ::std::vec::Vec<(::std::string::String, __rt::FieldDesc)> =
                    ::std::vec::Vec::new();
                #(
                    let __slot = match __rt::column_descriptor::<#col_tys>() {
                        __rt::FieldDesc::Structure { fields, .. } => {
                            fields.into_iter()
                                .find(|(n, _)| n == "value")
                                .map(|(_, f)| f)
                                .unwrap_or(__rt::FieldDesc::Variant)
                        }
                        other => other,
                    };
                    __value_fields.push((#col_names.into(), __slot));
                )*
                let __fields: ::std::vec::Vec<(::std::string::String, __rt::FieldDesc)> = ::std::vec![
                    ("labels".into(), __rt::FieldDesc::ScalarArray(__rt::ScalarType::String)),
                    ("value".into(), __rt::FieldDesc::Structure {
                        struct_id: "".into(),
                        fields: __value_fields.into(),
                    }),
                ];
                // pvxs `NTTable::build()` (nt.cpp:170-176) always carries
                // `descriptor`, `alarm`, and `timeStamp` after `labels` +
                // `value`; inject them so the derived type matches the
                // normative NTTable shape rather than a two-field stub.
                let __fields = __rt::ensure_nt_meta_desc("epics:nt/NTTable:1.0", __fields);
                __rt::FieldDesc::Structure {
                    struct_id: "epics:nt/NTTable:1.0".into(),
                    fields: __fields.into(),
                }
            }

            fn to_pv_field(&self) -> #krate::pvdata::PvField {
                use #krate::nt::typed::__rt;
                let mut __value_struct = __rt::PvStructure::new("");
                #(
                    let __col_field = <#col_tys as #krate::nt::TypedNT>::to_pv_field(&self.#col_idents);
                    let __slot = match __col_field {
                        __rt::PvField::Structure(inner) => {
                            inner.fields.into_iter()
                                .find(|(n, _)| n == "value")
                                .map(|(_, f)| f)
                                .unwrap_or(__rt::PvField::Scalar(__rt::ScalarValue::Int(0)))
                        }
                        other => other,
                    };
                    __value_struct.fields.push((#col_names.into(), __slot));
                )*
                let mut __labels: ::std::vec::Vec<__rt::ScalarValue> = ::std::vec::Vec::new();
                #(
                    __labels.push(__rt::ScalarValue::String(#col_names.into()));
                )*
                let mut __root = __rt::PvStructure::new("epics:nt/NTTable:1.0");
                __root.fields.push((
                    "labels".into(),
                    __rt::PvField::ScalarArray(__labels),
                ));
                __root.fields.push((
                    "value".into(),
                    __rt::PvField::Structure(__value_struct),
                ));
                // Mirror descriptor(): fill the normative NTTable metadata
                // (descriptor/alarm/timeStamp) with defaults.
                __root.fields = __rt::ensure_nt_meta_value("epics:nt/NTTable:1.0", __root.fields);
                __rt::PvField::Structure(__root)
            }

            fn from_pv_field(
                __field: &#krate::pvdata::PvField,
            ) -> ::std::result::Result<Self, #krate::nt::TypedNTError> {
                use #krate::nt::typed::__rt;
                let __s = match __field {
                    __rt::PvField::Structure(s) => s,
                    _ => return Err(__rt::wrong_type("<root>", "expected NTTable wrapper")),
                };
                if !(__s.struct_id.is_empty() || __s.struct_id == "epics:nt/NTTable:1.0") {
                    return Err(__rt::wrong_struct_id("epics:nt/NTTable:1.0", &__s.struct_id));
                }
                let __value_struct = match __s.get_field("value") {
                    ::std::option::Option::Some(__rt::PvField::Structure(v)) => v,
                    ::std::option::Option::Some(_) => {
                        return Err(__rt::wrong_type("value", "expected a structure of columns"));
                    }
                    ::std::option::Option::None => return Err(__rt::missing("value")),
                };
                #(
                    let #col_idents: #col_tys = {
                        let raw = __value_struct
                            .get_field(#col_names)
                            .ok_or_else(|| __rt::missing(#col_names))?;
                        // Wrap the raw column value in the inner type's
                        // expected NTScalarArray wrapper.
                        let __wrap_sid = match <#col_tys as #krate::nt::TypedNT>::descriptor() {
                            __rt::FieldDesc::Structure { struct_id, .. } => struct_id,
                            _ => "epics:nt/NTScalarArray:1.0".to_string(),
                        };
                        let mut __wrap = __rt::PvStructure::new(&__wrap_sid);
                        __wrap.fields.push(("value".into(), raw.clone()));
                        let __wrapped = __rt::PvField::Structure(__wrap);
                        <#col_tys as #krate::nt::TypedNT>::from_pv_field(&__wrapped)
                            .map_err(|e| __rt::wrong_type(#col_names, &e.to_string()))?
                    };
                )*
                Ok(Self {
                    #( #col_idents, )*
                })
            }
        }
    };
    expanded.into()
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}

#[cfg(test)]
mod nt_scalar_tests {
    use super::NtScalarFields;
    use syn::parse_quote;

    fn members(input: syn::DeriveInput) -> Result<Vec<String>, String> {
        NtScalarFields::parse(&input)
            .map(|f| f.meta.into_iter().map(|m| m.member).collect())
            .map_err(|e| e.to_string())
    }

    #[test]
    fn a_meta_field_goes_out_as_the_member_it_is_named_after() {
        let snake = members(parse_quote! {
            struct S {
                #[nt(meta)] alarm: A,
                #[nt(meta)] time_stamp: T,
                value: f64,
                #[nt(meta)] display: D,
                #[nt(meta)] control: C,
                #[nt(meta)] value_alarm: V,
            }
        });
        let wire = ["alarm", "timeStamp", "display", "control", "valueAlarm"];
        assert_eq!(snake.unwrap(), wire);
        let same = members(parse_quote! {
            struct S { value: f64, #[nt(meta)] timeStamp: T, #[nt(meta)] valueAlarm: V }
        });
        assert_eq!(same.unwrap(), ["timeStamp", "valueAlarm"]);
        let word = members(parse_quote! { struct S { value: f64, #[nt(meta)] timestamp: T } });
        assert_eq!(word.unwrap(), ["timeStamp"]);
    }

    #[test]
    fn another_name_needs_a_rename() {
        for input in [
            parse_quote! { struct S { value: f64, #[nt(meta)] stamp: T } },
            parse_quote! { struct S { value: f64, #[nt(meta)] Alarm: T } },
            parse_quote! { struct S { value: f64, #[nt(meta)] r#ref: T } },
        ] {
            let refused = members(input).unwrap_err();
            assert!(refused.contains("names no NTScalar member"), "{refused}");
        }
        let given = members(parse_quote! {
            struct S {
                value: f64,
                #[nt(meta, rename = "timeStamp")] stamp: T,
                #[nt(meta)] #[nt(rename = "timestamp")] timestamp: T,
                #[nt(rename = "_x9", meta)] r#ref: T,
            }
        });
        assert_eq!(given.unwrap(), ["timeStamp", "timestamp", "_x9"]);
        for bad in ["", "9x", "a-b", "a b", "\u{e9}"] {
            let refused = members(parse_quote! {
                struct S { value: f64, #[nt(meta, rename = #bad)] x: T }
            });
            assert!(refused.unwrap_err().contains("a member name is"), "{bad:?}");
        }
    }

    #[test]
    fn a_member_is_given_once() {
        for input in [
            parse_quote! { struct S { value: f64, #[nt(meta)] timestamp: T, #[nt(meta)] time_stamp: T } },
            parse_quote! { struct S { value: f64, #[nt(meta)] alarm: T, #[nt(meta, rename = "alarm")] a: T } },
            parse_quote! { struct S { value: f64, #[nt(meta, rename = "value")] a: T } },
        ] {
            let refused = members(input).unwrap_err();
            assert!(refused.contains("two fields for the member"), "{refused}");
        }
    }

    #[test]
    fn an_argument_that_does_nothing_is_refused() {
        for input in [
            parse_quote! { struct S { #[nt(foo)] value: f64 } },
            parse_quote! { struct S { #[nt(meta)] value: f64 } },
            parse_quote! { struct S { #[nt(rename = "v")] value: f64 } },
            parse_quote! { struct S { value: f64, #[nt(rename = "alarm")] alarm: T } },
            parse_quote! { struct S { value: f64, #[nt(meta, rename)] alarm: T } },
            parse_quote! { struct S { value: f64, #[nt(meta, rename = "a")] #[nt(rename = "b")] x: T } },
            parse_quote! { struct S { value: f64, #[nt] alarm: T } },
        ] {
            assert!(members(input).is_err());
        }
    }
}
