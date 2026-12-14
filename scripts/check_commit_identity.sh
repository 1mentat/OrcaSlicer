#!/usr/bin/env bash
# Fail when a commit's author or committer email looks like a machine's own name.
#
# With no user.email configured, git writes "<login>@<hostname>" into every commit, which
# publishes the local account name and the machine's host name. A real mail domain has a
# public suffix; a host name has none, or ends in a suffix that only resolves on a local network.
#
# Usage: check_commit_identity.sh [<git rev-list arguments>...]
#   With arguments, checks the commits they select, e.g. "HEAD --not origin/main".
#   Without arguments, checks the identity git would use for the next commit.
set -euo pipefail

# Domain suffixes that never belong to a public mail domain.
local_suffixes='local|localdomain|localhost|lan|home|internal|intranet|corp|private'

is_local_email() {
    local domain
    domain="$(printf '%s' "${1##*@}" | tr '[:upper:]' '[:lower:]')"
    [[ "$1" != *@* ]] && return 0
    [[ "$domain" != *.* ]] && return 0
    [[ "$domain" =~ \.(${local_suffixes})$ ]] && return 0
    return 1
}

failures=0

if [[ $# -eq 0 ]]; then
    for kind in AUTHOR COMMITTER; do
        ident="$(git var "GIT_${kind}_IDENT")"
        email="${ident#*<}"
        email="${email%%>*}"
        if is_local_email "$email"; then
            echo "The ${kind} email git would use is a machine name, not a mail address." >&2
            failures=1
        fi
    done
else
    while IFS=$'\t' read -r sha author committer; do
        for email in "$author" "$committer"; do
            if is_local_email "$email"; then
                # The address itself is not printed: the log of this check is public too.
                echo "Commit ${sha} carries a machine name as its author or committer email." >&2
                failures=1
                break
            fi
        done
    done < <(git log --format='%h%x09%ae%x09%ce' "$@")
fi

if [[ $failures -ne 0 ]]; then
    cat >&2 <<'EOF'

Set a real address before committing, for example a GitHub no-reply address:
  git config user.email "<id>+<login>@users.noreply.github.com"
and rewrite the listed commits with it (git commit --amend --reset-author, or a rebase).
EOF
    exit 1
fi
